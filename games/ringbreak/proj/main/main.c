// RINGBREAK — 360-degree Breakout, Guition JC3636F118C knob. Jeweled
// brick rings + core, machined paddle arc (knob 360), chrome ball.
// Baked PBR-style materials, dirty-rect rebake, 60fps. Host: -DRINGBREAK_HOST
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef RINGBREAK_HOST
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
#ifdef RINGBREAK_HOST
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
static int qlevel = 1; // start med, earn high after sustained fast frames (locked-60 first)
#define TRIG_N 1024
static float trig_sin[TRIG_N]; static int trig_ready;
static void trig_init(void){ if(trig_ready) return; trig_ready=1; for(int i=0;i<TRIG_N;i++) trig_sin[i]=sinf(i*TAU_F/TRIG_N); }
static inline float fast_sin(float a){ int i=(int)(a*(TRIG_N/TAU_F)); i&=TRIG_N-1; return trig_sin[i]; }
static inline float fast_cos(float a){ int i=(int)(a*(TRIG_N/TAU_F))+(TRIG_N/4); i&=TRIG_N-1; return trig_sin[i]; }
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

// ---------- audio synth (24kHz mono, upsampled to 48k jack) ----------
#define AUD_SR 24000.0f
static volatile int aud_mode;        // 0 music+sfx 1 sfx 2 mute
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 1;
static volatile int aud_intensity;   // 0 title 1 play 2 boss 3 over
static volatile int ev_zap, ev_boom, ev_power, ev_nova, ev_hit, ev_dash, ev_tick, ev_beep;
static volatile int aud_tick_hz = 2100;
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
                s_tick_ph += aud_tick_hz / AUD_SR; if (s_tick_ph >= 1) s_tick_ph -= 1;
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
#ifndef RINGBREAK_HOST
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

// ---------- RINGBREAK game ----------
// 360 Breakout: jeweled brick rings at center, machined paddle arc on rim
// (knob rotates 360), chrome ball. Art: PBR-style baked materials --
// bg+bricks+rim baked into scene_fb (glass bevel/specular/caustics/AO/
// contact shadows, dithered, filmic), dirty-rect rebake on brick change,
// chrome ball sprite + glow sprites prerendered, paddle shaded per-frame
// over its sector only. Per frame: memcpy scene + dynamics = 60fps.
enum { ST_TITLE, ST_INTRO, ST_PLAY, ST_OVER, ST_UNLOCKS };
enum { PU_WIDE, PU_MULTI, PU_LASER, PU_FIRE, PU_SLOW, PU_SHIELD, PU_LIFE, PU_MAGNET, PU_NOVA, PU_STAR, PU_COUNT };
enum { UN_WIDE, UN_SHIELD, UN_LIFE, UN_TRAIL, UN_SKIN_GOLD, UN_SKIN_ICE, UN_SKIN_VOID, UN_COUNT };
static const char *UN_NAMES[UN_COUNT] = {
    "START WIDE PADDLE", "START SHIELD", "EXTRA LIFE", "COMET TRAIL",
    "GOLD PADDLE", "ICE PADDLE", "VOID PADDLE" };
static const int UN_COST[UN_COUNT] = { 2500, 3000, 9000, 2000, 3500, 6000, 10000 };

#define RIM_R   164.0f   // paddle center radius
#define WALL_R  172.0f   // ball lost beyond this (unless paddle/shield)
#define BALL_R  7.0f
#define MAX_RINGS 5
#define MAX_SEG  36
#define MAX_BALLS 6
#define MAX_PART 512
#define MAX_PU 8
#define MAX_SHARD 96
#define MAX_LASER 16

typedef struct { int alive, hp, maxhp, kind; } brick_t; // kind 0 gem 1 metal 2 unbreak 3 explosive
static brick_t bricks[MAX_RINGS][MAX_SEG];
static int ring_segs[MAX_RINGS], ring_count;
static float ring_r0[MAX_RINGS], ring_r1[MAX_RINGS]; // inner/outer radius
static int bricks_left, core_hp, core_max, core_alive;
typedef struct { int alive, stuck; float x, y, vx, vy, spd; float trail_x[14], trail_y[14]; int trail_i; } ball_t;
static ball_t balls[MAX_BALLS];
typedef struct { int alive; float x, y, vx, vy, life, drag, size; int r, g, b; } part_t;
static part_t parts[MAX_PART]; static int part_cursor;
typedef struct { int alive; float x, y, vx, vy, ang, rot, life; int r, g, b; } shard_t;
static shard_t shards[MAX_SHARD]; static int shard_cursor;
typedef struct { int alive, type; float ang, rad, vr; } powerup_t;
static powerup_t powerups[MAX_PU];
typedef struct { int alive; float x, y, vx, vy; } laserbolt_t;
static laserbolt_t lasers[MAX_LASER];
typedef struct { float x, y, life; char txt[16]; int r, g, b; } float_txt_t;
static float_txt_t ftxt[10]; static int ftxt_cursor;

static int state = ST_TITLE;
static float state_t, game_t, timescale = 1.0f, slowmo_t;
static float paddle_ang = -PI_F / 2, paddle_target = -PI_F / 2, paddle_vel;
static float paddle_half = 0.30f; // radians half-width
static float wide_t, fire_t, slow_t, magnet_t, laser_t, shield_t, starpu_t;
static int core_phase, lives_at_level_start, drop_dry;
static int shield_charges, lives, attract = 1, settings_open;
static int bright_pct = 100;
static int score, hi_score, combo, combo_best; static float combo_t;
static int bank_points, unlock_mask, skin_id, unlocked_level = 1, sel_level = 1;
static int level_best[14], run_banked, level;
static float shake_t, flash_t, banner_t, osd_until, intro_t;
static char banner[40], osd_text[32];
static char initials[4] = "AAA";
static float laser_cd, catch_t; static int catching;
static float shock_r = -1; static int shock_cr, shock_cg, shock_cb;
static int bricks_broken_run;

static const char *LEVEL_NAMES[14] = { "", "RUBY RING", "SAPPHIRE DEEP", "EMERALD SPIRAL",
    "AMETHYST FORT", "GOLDEN VAULT", "OBSIDIAN CORE", "CRIMSON CHECKER",
    "AZURE SPOKES", "JADE LABYRINTH", "THE CROWN JEWEL", "PRISM REVENGE",
    "VOID CATHEDRAL", "INFINITE ORC" };
// gemstone themes: nebula rgb, brick base rgb, accent rgb
static const int THEME[14][9] = {
 {0,0,0, 0,0,0, 0,0,0},
 {46,10,22, 214,36,64, 255,120,140},   // ruby
 {10,22,58, 36,96,230, 120,200,255},   // sapphire
 {8,44,30, 24,196,110, 140,255,190},   // emerald
 {38,14,62, 150,64,230, 220,160,255},  // amethyst
 {52,36,8, 232,168,32, 255,230,150},   // gold
 {22,22,30, 90,96,120, 200,215,255},   // obsidian
 {58,16,12, 240,80,40, 255,190,120},   // crimson
 {8,40,56, 32,180,220, 160,240,255},   // azure
 {10,48,40, 40,210,160, 190,255,225},  // jade
 {44,30,64, 255,200,80, 255,240,200},  // crown
 {20,50,60, 80,255,220, 200,255,245},  // prism
 {12,8,28, 130,90,255, 230,200,255},   // void
 {54,24,8, 255,120,40, 255,220,150},   // infinite orc
};
static int th_nr, th_ng, th_nb, th_br, th_bg, th_bb, th_ar, th_ag, th_ab;
static void theme_set(int lv) {
    const int *t = THEME[lv < 1 ? 1 : lv > 13 ? 13 : lv];
    th_nr=t[0]; th_ng=t[1]; th_nb=t[2]; th_br=t[3]; th_bg=t[4]; th_bb=t[5];
    th_ar=t[6]; th_ag=t[7]; th_ab=t[8];
}
static int has_unlock(int u) { return (unlock_mask >> u) & 1; }
static int unlocks_owned(void) { int n=0; for (int i=0;i<UN_COUNT;i++) n+=has_unlock(i); return n; }
static int next_unlock_cost(void) {
    int best=-1; for (int i=0;i<UN_COUNT;i++) if(!has_unlock(i)&&(best<0||UN_COST[i]<best)) best=UN_COST[i];
    return best;
}
static void save_meta(void);
static void show_banner(const char *s) { snprintf(banner, sizeof(banner), "%s", s); banner_t = 2.2f; }
static void osd(const char *s, float t) { snprintf(osd_text, sizeof(osd_text), "%s", s); osd_until = t + 1.6f; }

// ---------- baked art ----------
static uint16_t *scene_fb; // bg + bricks + core (rebaked dirty on change)
// ordered dither + filmic grade -> RGB565 (kills banding)
static const int bayer[4][4] = {{0,8,2,10},{12,4,14,6},{3,11,1,9},{15,7,13,5}};
static uint8_t grade_lut[640]; static int grade_ready;
static void grade_init(void){ if(grade_ready) return; grade_ready=1;
  for(int i=0;i<640;i++){ float v=i*1.0f; float o=v<=0?0:255.0f*v/(v+165.0f)*1.55f; grade_lut[i]=o>255?255:(uint8_t)o; } }
static inline uint16_t grade_px(float r, float g, float b, int x, int y) {
    if(!grade_ready) grade_init();
    int d = (int)((bayer[y & 3][x & 3] - 7.5f) * 0.55f);
    int ri=r<0?0:r>639?639:(int)r, gi=g<0?0:g>639?639:(int)g, bi=b<0?0:b>639?639:(int)b;
    return C(grade_lut[ri]+d, grade_lut[gi]+d, grade_lut[bi]+d);
}
// light from upper-left, consistent everywhere
#define LX (-0.55f)
#define LY (-0.83f)

static void bg_prerender(void) {
    theme_set(level > 0 ? level : sel_level);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            float dx = (x - CX), dy = (y - CY);
            float d = sqrtf(dx * dx + dy * dy);
            float n = vnoise(x * 0.010f, y * 0.010f) * 0.55f
                    + vnoise(x * 0.030f + 7, y * 0.030f) * 0.30f
                    + vnoise(x * 0.085f, y * 0.085f + 3) * 0.15f;
            float n2 = vnoise(x * 0.018f + 31, y * 0.018f + 17);
            float wisps = powf(clampf(n * 0.7f + n2 * 0.55f - 0.28f, 0, 1), 1.6f);
            float vig = clampf(1.18f - (d / 180.0f) * (d / 180.0f) * 0.95f, 0.04f, 1.0f);
            float r = (5 + wisps * th_nr * 2.9f + n2 * th_nr * 0.35f) * vig;
            float g = (4 + wisps * th_ng * 2.9f + n2 * th_ng * 0.35f) * vig;
            float b = (12 + wisps * th_nb * 2.9f + n2 * th_nb * 0.35f) * vig;
            // deep-space depth: faint blue floor + core under-glow
            float core = clampf(1.0f - d / 95.0f, 0, 1); core *= core;
            r += th_br * 0.16f * core; g += th_bg * 0.16f * core; b += th_bb * 0.16f * core;
            bg_fb[y * W + x] = grade_px(r, g, b, x, y);
        }
    // parallax starfield: 3 depth layers, brighter stars get cross sparkle
    for (int layer = 0; layer < 3; layer++) {
        int count = layer == 0 ? 420 : layer == 1 ? 200 : 70;
        for (int i = 0; i < count; i++) {
            float a = rndf() * TAU_F, rr = sqrtf(rndf()) * 177.0f;
            int x = (int)(CX + rr * cosf(a)), y = (int)(CY + rr * sinf(a));
            if ((unsigned)x >= W || (unsigned)y >= H) continue;
            int br = layer == 0 ? 18 + (int)(rndf() * 40)
                   : layer == 1 ? 50 + (int)(rndf() * 80)
                                : 130 + (int)(rndf() * 125);
            int warm = rndf() < 0.3f;
            uint16_t *p = &bg_fb[y * W + x];
            int cr, cg, cb; unpack(*p, &cr, &cg, &cb);
            *p = C(cr + br, cg + br, cb + (warm ? br * 3 / 4 : br + 18));
            if (layer == 2 && br > 200) { // sparkle cross
                int s = br / 3;
                if (x + 1 < W) { int r2,g2,b2; unpack(bg_fb[y*W+x+1],&r2,&g2,&b2); bg_fb[y*W+x+1]=C(r2+s,g2+s,b2+s); }
                if (x > 0)     { int r2,g2,b2; unpack(bg_fb[y*W+x-1],&r2,&g2,&b2); bg_fb[y*W+x-1]=C(r2+s,g2+s,b2+s); }
                if (y + 1 < H) { int r2,g2,b2; unpack(bg_fb[(y+1)*W+x],&r2,&g2,&b2); bg_fb[(y+1)*W+x]=C(r2+s,g2+s,b2+s); }
                if (y > 0)     { int r2,g2,b2; unpack(bg_fb[(y-1)*W+x],&r2,&g2,&b2); bg_fb[(y-1)*W+x]=C(r2+s,g2+s,b2+s); }
            }
        }
    }
    // ornate engraved metal rim: brushed annulus, tick engravings, wear
    uint16_t *save = g_fb; g_fb = bg_fb;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            float dx = x - CX, dy = y - CY;
            float d = sqrtf(dx * dx + dy * dy);
            if (d < 168.0f || d > 179.5f) continue;
            float ang = atan2f(dy, dx);
            float u = (d - 168.0f) / 11.5f;              // across rim
            float brush = 0.5f + 0.5f * sinf(ang * 720.0f + vnoise(x * 0.4f, y * 0.4f) * 6.0f);
            float sheen = powf(clampf(0.5f + 0.5f * (dx * LX + dy * LY) / (d + 0.01f), 0, 1), 3.0f);
            float base = 26 + 46 * sinf(u * PI_F) + brush * 10 + sheen * 90;
            // engraved ticks every 6 degrees, long every 30
            float tick = fmodf(ang * 180.0f / PI_F + 360.0f, 6.0f);
            float tick30 = fmodf(ang * 180.0f / PI_F + 360.0f, 30.0f);
            int engraved = (tick < 0.55f && u > 0.25f && u < 0.75f) ||
                           (tick30 < 0.8f && u > 0.12f && u < 0.88f);
            float wear = vnoise(x * 0.11f + 51, y * 0.11f) > 0.78f ? 22.0f : 0.0f;
            float r = base * 0.92f + th_ar * 0.10f * sheen + wear;
            float g = base * 0.98f + th_ag * 0.10f * sheen + wear;
            float b = base * 1.12f + th_ab * 0.10f * sheen + wear;
            if (engraved) { r *= 0.32f; g *= 0.32f; b *= 0.36f; }
            if (d < 169.2f) { r += th_ar * 0.35f; g += th_ag * 0.35f; b += th_ab * 0.35f; } // neon inner lip
            bg_fb[y * W + x] = grade_px(r, g, b, x, y);
        }
    // faint guide rings in playfield
    ring_glow(CX, CY, 150, 1.6f, th_ar, th_ag, th_ab, 0.16f);
    ring_glow(CX, CY, 118, 1.4f, th_ar, th_ag, th_ab, 0.10f);
    g_fb = save;
    memcpy(scene_fb, bg_fb, W * H * 2);
}
typedef struct { float ang, rad, tw; } star_t;
static star_t stars[70];
static void stars_init(void) { trig_init(); grade_init();
    for (int i = 0; i < 70; i++) {
        stars[i].ang = rndf() * TAU_F;
        stars[i].rad = 24 + sqrtf(rndf()) * 148;
        stars[i].tw = rndf() * TAU_F;
    }
}

// brick color by ring (gem gradient across rings, hue shift)
static void brick_base_color(int ring, int kind, float *r, float *g, float *b) {
    if (kind == 1) { *r = 168; *g = 176; *b = 192; return; }        // metal
    if (kind == 2) { *r = 52; *g = 56; *b = 68; return; }           // unbreakable obsidian
    if (kind == 3) { *r = 255; *g = 120; *b = 24; return; }         // explosive
    float f = ring_count > 1 ? (float)ring / (ring_count - 1) : 0;   // outer->inner
    *r = th_br * (1.05f - 0.35f * f) + th_ar * 0.35f * f;
    *g = th_bg * (1.05f - 0.35f * f) + th_ag * 0.35f * f;
    *b = th_bb * (1.05f - 0.35f * f) + th_ab * 0.35f * f;
}
// Shade one brick pixel. u: 0..1 along arc, v: 0..1 inner->outer edge.
static void brick_shade(int ring, int seg, float u, float v, float ang,
                        float *r, float *g, float *b) {
    brick_t *br = &bricks[ring][seg];
    float brc, bgc, bbc; brick_base_color(ring, br->kind, &brc, &bgc, &bbc);
    // bevel: distance to nearest edge (in px-ish units)
    float arc_len = (TAU_F / ring_segs[ring]) * (ring_r0[ring] + ring_r1[ring]) * 0.5f;
    float du = fminf(u, 1 - u) * arc_len;
    float dv = fminf(v, 1 - v) * (ring_r1[ring] - ring_r0[ring]);
    float edge = fminf(du, dv);
    float bevel = clampf(edge / 3.2f, 0, 1); bevel = bevel * bevel * (3 - 2 * bevel);
    // surface normal fake: bevel tilts toward nearest edge; flat top faces viewer
    float nx = 0, ny = 0;
    float tangx = -sinf(ang), tangy = cosf(ang);
    float radx = cosf(ang), rady = sinf(ang);
    if (du < dv) { float s = u < 0.5f ? -1 : 1; nx = tangx * s; ny = tangy * s; }
    else         { float s = v < 0.5f ? -1 : 1; nx = radx * s;  ny = rady * s; }
    float ndl = clampf(0.55f + 0.75f * (nx * LX + ny * LY) * (1 - bevel), 0.08f, 1.5f);
    // glass body: radial gradient (lighter outer), inner glow, refraction fake
    float body = 0.55f + 0.75f * v;
    float caustic = powf(vnoise(u * 6 + ring * 13.7f, v * 4 + seg * 3.1f), 2.8f) * 0.6f;
    float facet = 0.85f + 0.30f * vnoise(seg * 7.3f + ring, u * 3.0f);
    float mul = body * ndl * facet * (0.22f + 0.95f * bevel);
    *r = brc * mul * 1.25f + brc * caustic * 0.35f;
    *g = bgc * mul * 1.25f + bgc * caustic * 0.35f;
    *b = bbc * mul * 1.25f + bbc * caustic * 0.35f;
    // specular streak: diagonal band, position shifts with brick angle (env reflection)
    float streak = expf(-powf((u * 0.75f + v * 0.45f - 0.42f - 0.18f * sinf(ang * 2 + 0.7f)) * 4.6f, 2.0f));
    float spec = streak * (br->kind == 1 ? 150.0f : 85.0f) * bevel;
    *r += spec; *g += spec; *b += spec * 1.05f;
    // bright top-left bevel catchlight
    float catchl = clampf((nx * LX + ny * LY), 0, 1) * (1 - bevel);
    *r += catchl * 130; *g += catchl * 135; *b += catchl * 145;
    // damage cracks darken + desaturate
    if (br->maxhp > 1 && br->hp < br->maxhp && br->kind != 2) {
        float dmg = 1.0f - (float)br->hp / br->maxhp;
        float crack = vnoise(u * 22 + seg * 5.0f, v * 16 + ring * 9.0f);
        float cm = crack > 0.62f - dmg * 0.25f ? 0.35f : 1.0f - dmg * 0.3f;
        *r *= cm; *g *= cm; *b *= cm;
    }
    if (br->kind == 3) { // explosive core pulse baked bright center
        float pulse = expf(-((u-0.5f)*(u-0.5f) + (v-0.5f)*(v-0.5f)) * 14.0f);
        *r += pulse * 160; *g += pulse * 90; *b += pulse * 20;
    }
    if (br->kind == 1) { // brushed metal streaks
        float brush = 0.9f + 0.2f * sinf(u * arc_len * 2.4f);
        *r *= brush; *g *= brush; *b *= brush;
    }
}
// Bake bricks+core into scene_fb over rect (dirty rebake). Restores bg first.
static void bake_rect(int x0, int y0, int x1, int y1) {
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= W) x1 = W - 1;
    if (y1 >= H) y1 = H - 1;
    for (int y = y0; y <= y1; y++)
        memcpy(&scene_fb[y * W + x0], &bg_fb[y * W + x0], (x1 - x0 + 1) * 2);
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
            float dx = x - CX, dy = y - CY;
            float d = sqrtf(dx * dx + dy * dy);
            // contact shadow: bricks cast down-right (light upper-left)
            float sx = x - 5, sy = y - 6;
            float sd = sqrtf((sx - CX) * (sx - CX) + (sy - CY) * (sy - CY));
            int shadow = 0;
            for (int ring = 0; ring < ring_count; ring++) {
                if (sd < ring_r0[ring] - 1 || sd > ring_r1[ring] + 1) continue;
                float sang = atan2f(sy - CY, sx - CX);
                if (sang < 0) sang += TAU_F;
                int seg = (int)(sang / TAU_F * ring_segs[ring]) % ring_segs[ring];
                if (bricks[ring][seg].alive) shadow = 1;
                break;
            }
            float r = -1, g = 0, b = 0;
            int hit = 0;
            for (int ring = 0; ring < ring_count; ring++) {
                if (d < ring_r0[ring] || d > ring_r1[ring]) continue;
                float ang = atan2f(dy, dx);
                if (ang < 0) ang += TAU_F;
                float segf = ang / TAU_F * ring_segs[ring];
                int seg = (int)segf % ring_segs[ring];
                if (!bricks[ring][seg].alive) break;
                float u = segf - (int)segf;
                float v = (d - ring_r0[ring]) / (ring_r1[ring] - ring_r0[ring]);
                // mortar gap between bricks (AO in gaps)
                float arc_len = (TAU_F / ring_segs[ring]) * d;
                if (fminf(u, 1 - u) * arc_len < 1.1f || fminf(v, 1 - v) * (ring_r1[ring] - ring_r0[ring]) < 1.1f)
                    break;
                brick_shade(ring, seg, u, v, ang, &r, &g, &b);
                hit = 1;
                break;
            }
            if (!hit && core_alive && d < 25.0f) {
                // jeweled core: faceted sphere, env reflection, inner fire
                float ang = atan2f(dy, dx);
                float nz = sqrtf(clampf(1 - (d / 25.0f) * (d / 25.0f), 0, 1));
                float nx = dx / 25.0f, ny = dy / 25.0f;
                float ndl = clampf(nx * LX + ny * LY, -1, 1) * 0.5f + 0.5f;
                float facet = 0.55f + 0.85f * vnoise(cosf(ang) * 3 + 9, sinf(ang) * 3 + d * 0.08f);
                float fire = powf(vnoise(x * 0.06f + 3, y * 0.06f), 2.0f);
                float hp_f = core_max ? (float)core_hp / core_max : 1;
                r = (th_br * (0.10f + 1.25f * ndl * ndl) + 255 * fire * 0.45f) * facet;
                g = (th_bg * (0.10f + 1.25f * ndl * ndl) + th_ag * fire * 0.35f) * facet;
                b = (th_bb * (0.10f + 1.25f * ndl * ndl) + th_ab * fire * 0.35f) * facet;
                float spec = powf(clampf(nz * 0.6f + ndl * 0.55f, 0, 1), 22.0f) * 230;
                r += spec; g += spec; b += spec;
                float rim = powf(1 - nz, 3.0f);
                r += th_ar * rim * 0.8f; g += th_ag * rim * 0.8f; b += th_ab * rim * 0.8f;
                if (hp_f < 0.5f) { r *= 0.7f; g *= 0.7f; b *= 0.7f; }
                hit = 1;
            }
            if (hit) {
                scene_fb[y * W + x] = grade_px(r, g, b, x, y);
            } else if (shadow) {
                int cr, cg, cb; unpack(scene_fb[y * W + x], &cr, &cg, &cb);
                scene_fb[y * W + x] = C(cr * 2 / 5, cg * 2 / 5, cb * 2 / 5);
            }
        }
}
static void bake_all(void) { bake_rect(0, 0, W - 1, H - 1); }
static void bake_brick_dirty(int ring, int seg) {
    float a0 = seg * TAU_F / ring_segs[ring], a1 = (seg + 1) * TAU_F / ring_segs[ring];
    float r1 = ring_r1[ring] + 9;
    int x0 = W, y0 = H, x1 = 0, y1 = 0;
    for (int i = 0; i <= 8; i++) {
        float a = a0 + (a1 - a0) * i / 8;
        for (int rr = 0; rr < 2; rr++) {
            float rad = rr ? r1 : ring_r0[ring] - 4;
            int x = (int)(CX + rad * cosf(a)), y = (int)(CY + rad * sinf(a));
            if (x < x0) x0 = x;
            if (x > x1) x1 = x;
            if (y < y0) y0 = y;
            if (y > y1) y1 = y;
        }
    }
    bake_rect(x0 - 8, y0 - 8, x1 + 8, y1 + 10);
}
// chrome ball sprite 30x30 (env reflection bands + specular + rim), theme-tinted
#define BALL_SPR 30
static uint16_t ball_spr[BALL_SPR * BALL_SPR];
static uint8_t ball_mask[BALL_SPR * BALL_SPR];
static void ball_sprite_bake(void) {
    for (int y = 0; y < BALL_SPR; y++)
        for (int x = 0; x < BALL_SPR; x++) {
            float dx = (x - 14.5f) / 13.5f, dy = (y - 14.5f) / 13.5f;
            float d2 = dx * dx + dy * dy;
            int i = y * BALL_SPR + x;
            if (d2 > 1) { ball_mask[i] = 0; continue; }
            float nz = sqrtf(1 - d2);
            float ndl = clampf(dx * LX + dy * LY, -1, 1) * 0.5f + 0.5f;
            // chrome env: horizon band + sky/floor gradient reflected
            float env = 0.22f + 0.85f * powf(ndl, 1.6f)
                      + 0.55f * expf(-powf(dy + 0.12f, 2.0f) * 18.0f)   // horizon streak
                      + 0.30f * expf(-powf(dy - 0.55f, 2.0f) * 10.0f);  // floor bounce
            float r = 235 * env, g = 242 * env, b = 255 * env;
            float spec = powf(clampf(nz * 0.55f + ndl * 0.6f, 0, 1), 30.0f) * 255;
            r += spec; g += spec; b += spec;
            float rim = powf(1 - nz, 3.5f);
            r += th_ar * rim * 0.9f; g += th_ag * rim * 0.9f; b += th_ab * rim * 0.9f;
            ball_spr[i] = grade_px(r, g, b, x, y);
            ball_mask[i] = d2 > 0.92f ? (uint8_t)(255 * (1 - d2) / 0.08f) : 255;
        }
}
// soft glow sprite (additive), 48x48 falloff
#define GLOW_SPR 48
static uint8_t glow_spr[GLOW_SPR * GLOW_SPR];
static void glow_sprite_bake(void) {
    for (int y = 0; y < GLOW_SPR; y++)
        for (int x = 0; x < GLOW_SPR; x++) {
            float dx = (x - 23.5f) / 23.5f, dy = (y - 23.5f) / 23.5f;
            float d2 = dx * dx + dy * dy;
            glow_spr[y * GLOW_SPR + x] = d2 >= 1 ? 0 : (uint8_t)(255 * powf(1 - d2, 2.2f));
        }
}
static void glow_blit(float cx, float cy, float scale, int r, int g, int b, float gain) {
    int sz = (int)(GLOW_SPR * scale);
    if (sz < 4) return;
    int x0 = (int)cx - sz / 2, y0 = (int)cy - sz / 2;
    for (int y = 0; y < sz; y++) {
        int fy = y0 + y; if ((unsigned)fy >= H) continue;
        int sy = y * GLOW_SPR / sz;
        for (int x = 0; x < sz; x++) {
            int fx = x0 + x; if ((unsigned)fx >= W) continue;
            int a = glow_spr[sy * GLOW_SPR + x * GLOW_SPR / sz];
            if (!a) continue;
            float f = a * gain / 255.0f;
            add_px(fx, fy, (int)(r * f), (int)(g * f), (int)(b * f));
        }
    }
}
static void ball_blit(float cx, float cy, int fire) {
    // soft shadow offset down-right
    if (qlevel == 0) glow_blit(cx + 6, cy + 8, 0.62f, -70, -70, -70, 0.55f);
    int x0 = (int)(cx - 15), y0 = (int)(cy - 15);
    for (int y = 0; y < BALL_SPR; y++) {
        int fy = y0 + y; if ((unsigned)fy >= H) continue;
        for (int x = 0; x < BALL_SPR; x++) {
            int fx = x0 + x; if ((unsigned)fx >= W) continue;
            int i = y * BALL_SPR + x;
            uint8_t m = ball_mask[i];
            if (!m) continue;
            if (m == 255) g_fb[fy * W + fx] = ball_spr[i];
            else {
                int r1,g1,b1,r2,g2,b2;
                unpack(ball_spr[i], &r1,&g1,&b1); unpack(g_fb[fy*W+fx], &r2,&g2,&b2);
                g_fb[fy * W + fx] = C(r2 + (r1-r2)*m/255, g2 + (g1-g2)*m/255, b2 + (b1-b2)*m/255);
            }
        }
    }
    if (fire) glow_blit(cx, cy, 1.15f, 255, 130, 40, 0.85f);
    else if (qlevel == 0) glow_blit(cx, cy, 0.8f, th_ar, th_ag, th_ab, 0.38f);
}

// ---------- levels ----------
static void level_build(int lv) {
    level = lv;
    theme_set(lv);
    memset(bricks, 0, sizeof(bricks));
    ring_count = lv <= 2 ? 3 : lv <= 5 ? 4 : 5;
    float r_out = 132.0f;
    for (int ring = 0; ring < ring_count; ring++) {
        float r1 = r_out - ring * 17.0f;
        ring_r1[ring] = r1; ring_r0[ring] = r1 - 14.0f;
        ring_segs[ring] = 24 - ring * 2; // 24,22,20,18,16
    }
    bricks_left = 0;
    for (int ring = 0; ring < ring_count; ring++)
        for (int seg = 0; seg < ring_segs[ring]; seg++) {
            int on = 1, kind = 0, hp = 1;
            switch (lv) {
            case 1: on = !(ring == 2 && seg % 4 == 0); break;                    // ruby ring gaps
            case 2: on = !((seg + ring * 3) % 7 == 0); hp = ring == 0 ? 2 : 1; break;
            case 3: on = ((seg + ring * 2) % 9) < 7; break;                      // spiral
            case 4: on = 1; kind = ring == 0 ? 1 : 0; hp = ring == 0 ? 3 : ring == 1 ? 2 : 1; break;
            case 5: on = seg % 6 != 5 || ring == 3; kind = (seg % 11 == 0) ? 3 : 0; hp = ring < 2 ? 2 : 1; break;
            case 6: on = 1; kind = (seg % 8 == 0 && ring < 3) ? 2 : ring == 4 ? 1 : 0; hp = ring == 4 ? 3 : 2; break;
            case 7: on = ((seg + ring) & 1) == 0 || ring == 4; hp = ring < 2 ? 2 : 1; kind = seg % 13 == 0 ? 3 : 0; break;
            case 8: on = (seg % 3 != 0) || ring == 0; hp = ring == 0 ? 3 : 2; kind = ring == 0 ? 1 : 0; break;
            case 9: on = ((seg * 7 + ring * 5) % 11) < 8; hp = 2; kind = (seg + ring) % 10 == 0 ? 3 : (seg % 9 == 0 ? 2 : 0); break;
            case 11: on = ((seg*3+ring*7)%13)<10; hp=ring<2?3:2; kind=seg%9==0?3:(ring==4?1:0); break;
            case 12: on = (seg%4!=0)||ring==2; hp=3; kind=(seg+ring)%8==0?2:(seg%11==0?3:0); break;
            case 13: on = 1; hp=ring<3?3:2; kind=ring==0?1:(seg%6==0?3:0); break;
            default: on = 1; hp = ring < 2 ? 3 : 2; kind = ring == 0 ? 1 : (seg % 7 == 0 ? 3 : 0); break;
            }
            if (!on) continue;
            bricks[ring][seg].alive = 1;
            bricks[ring][seg].kind = kind;
            bricks[ring][seg].hp = bricks[ring][seg].maxhp = kind == 2 ? 99 : hp;
            if (kind != 2) bricks_left++;
        }
    core_alive = 1; core_phase = 0; core_max = core_hp = 4 + lv * 2;
    bg_prerender();
    ball_sprite_bake();
    bake_all();
}
static void spawn_part(float x, float y, float vx, float vy, float life, float size, int r, int g, int b) {
    part_t *p = &parts[part_cursor]; part_cursor = (part_cursor + 1) % MAX_PART;
    p->alive = 1; p->x=x; p->y=y; p->vx=vx; p->vy=vy; p->life=life; p->size=size;
    p->drag = 2.2f; p->r=r; p->g=g; p->b=b;
}
static void explode(float x, float y, int n, int r, int g, int b, float spd) {
    if (qlevel == 2) n /= 2;
    for (int i = 0; i < n; i++) {
        float a = rndf() * TAU_F, s = spd * (0.25f + rndf());
        spawn_part(x, y, cosf(a)*s, sinf(a)*s, 0.35f + rndf()*0.7f, 1 + rndf()*2.2f, r, g, b);
    }
}
static void spawn_shards(float x, float y, float ang, int r, int g, int b) {
    int n = qlevel == 2 ? 4 : 8;
    for (int i = 0; i < n; i++) {
        shard_t *s = &shards[shard_cursor]; shard_cursor = (shard_cursor + 1) % MAX_SHARD;
        float a = ang + (rndf() - 0.5f) * 1.6f, spd = 40 + rndf() * 130;
        s->alive = 1; s->x=x; s->y=y; s->vx=cosf(a)*spd; s->vy=sinf(a)*spd;
        s->ang = rndf()*TAU_F; s->rot = (rndf()-0.5f)*14; s->life = 0.5f + rndf()*0.6f;
        s->r=r; s->g=g; s->b=b;
    }
}
static float ftxt_last;
static void float_text(float x, float y, const char *txt, int r, int g, int b) {
    if (game_t - ftxt_last < 0.09f) return;
    ftxt_last = game_t;
    float_txt_t *f = &ftxt[ftxt_cursor]; ftxt_cursor = (ftxt_cursor + 1) % 10;
    f->x=x; f->y=y; f->life=1.1f; snprintf(f->txt, sizeof(f->txt), "%s", txt);
    f->r=r; f->g=g; f->b=b;
}
static const char *pu_label(int t) {
    static const char *L[PU_COUNT] = {"WIDE","MULTIBALL","LASER","FIREBALL","SLOW","SHIELD","+LIFE","MAGNET","NOVA","STAR x2"};
    return L[t];
}
static void drop_powerup(float ang, float rad) {
    for (int i = 0; i < MAX_PU; i++) if (!powerups[i].alive) {
        powerups[i].alive = 1;
        static const int wt[PU_COUNT]={16,12,11,10,9,11,4,10,5,6}; int roll=(int)(rndf()*94), tt=0;
        while(tt<PU_COUNT-1 && roll>=wt[tt]){ roll-=wt[tt]; tt++; }
        if(tt==PU_LIFE && lives>=5) tt=PU_STAR;
        powerups[i].type = tt; drop_dry = 0;
        powerups[i].ang = ang; powerups[i].rad = rad; powerups[i].vr = 34;
        return;
    }
}
static void add_score(int pts, float x, float y) {
    int mult = 1 + combo / 8; if (mult > 8) mult = 8; if (starpu_t > 0) mult *= 2;
    score += pts * mult;
    char buf[16]; snprintf(buf, sizeof(buf), "+%d", pts * mult);
    float_text(x, y, buf, 255, 236, 170);
}
static void bank_run(void) {
    if (run_banked) return;
    run_banked = 1;
    bank_points += score;
    if (score > hi_score) { hi_score = score; }
    if (level >= 1 && level <= 13 && score > level_best[level]) level_best[level] = score;
    save_meta();
    printf("BANK +%d total=%d hi=%d\n", score, bank_points, hi_score);
}
static void haptic(uint8_t effect, int min_gap_ms);
static void level_clear(void);
static void break_brick(int ring, int seg, int chained) {
    brick_t *br = &bricks[ring][seg];
    if (!br->alive || br->kind == 2) return;
    float ang = (seg + 0.5f) * TAU_F / ring_segs[ring];
    float rad = (ring_r0[ring] + ring_r1[ring]) * 0.5f;
    float x = CX + rad * cosf(ang), y = CY + rad * sinf(ang);
    float cr, cg, cb; brick_base_color(ring, br->kind, &cr, &cg, &cb);
    int was_explosive = br->kind == 3;
    br->alive = 0; bricks_left--; bricks_broken_run++;
    combo++; combo_t = 3.0f; if (combo > combo_best) combo_best = combo; aud_tick_hz = 1500 + (combo>24?24:combo)*55;
    add_score(50 + ring * 25 + level * 5, x, y);
    explode(x, y, 16, (int)cr, (int)cg, (int)cb, 120);
    spawn_shards(x, y, ang, (int)cr, (int)cg, (int)cb);
    bake_brick_dirty(ring, seg);
    ev_tick++; // brick crack arpeggio via tick pitch handled in audio by combo
    haptic(14, 45);
    if (!chained) { drop_dry++; float pc=0.13f+drop_dry*0.012f; if(pc>0.38f)pc=0.38f; if(rndf()<pc) drop_powerup(ang, rad); }
    if (was_explosive) {
        ev_boom++; shake_t = fmaxf(shake_t, 0.35f); flash_t = fmaxf(flash_t, 0.25f);
        shock_r = 6; shock_cr = 255; shock_cg = 150; shock_cb = 60;
        explode(x, y, 42, 255, 160, 60, 210);
        for (int dr = -1; dr <= 1; dr++) for (int ds = -1; ds <= 1; ds++) {
            int r2 = ring + dr; if (r2 < 0 || r2 >= ring_count) continue;
            int s2 = (int)((seg + ds + ring_segs[r2]) % ring_segs[r2]);
            // map segment by angle for differing seg counts
            s2 = (int)(ang / TAU_F * ring_segs[r2] + ds + ring_segs[r2]) % ring_segs[r2];
            if (bricks[r2][s2].alive && bricks[r2][s2].kind != 2) {
                bricks[r2][s2].hp -= 2;
                if (bricks[r2][s2].hp <= 0) break_brick(r2, s2, 1);
                else bake_brick_dirty(r2, s2);
            }
        }
    }
    if (bricks_left <= 0 && core_alive) show_banner("BREAK THE CORE!");
    if (bricks_left <= 0 && !core_alive) level_clear();
}
static void damage_brick(int ring, int seg, int dmg) {
    brick_t *br = &bricks[ring][seg];
    if (!br->alive) return;
    if (br->kind == 2) { ev_tick++; return; }
    br->hp -= dmg;
    if (br->hp <= 0) break_brick(ring, seg, 0);
    else {
        float ang = (seg + 0.5f) * TAU_F / ring_segs[ring];
        float rad = (ring_r0[ring] + ring_r1[ring]) * 0.5f;
        explode(CX + rad*cosf(ang), CY + rad*sinf(ang), 7, 220, 230, 255, 90);
        bake_brick_dirty(ring, seg);
        ev_tick++;
    }
}
static void reset_balls_stuck(void) {
    memset(balls, 0, sizeof(balls));
    balls[0].alive = 1; balls[0].stuck = 1;
    balls[0].spd = 205 + level * 9;
    balls[0].x = CX + (RIM_R - BALL_R - 2) * cosf(paddle_ang);
    balls[0].y = CY + (RIM_R - BALL_R - 2) * sinf(paddle_ang);
}
static void reset_run(void) {
    score = 0; combo = 0; combo_best = 0; combo_t = 0;
    lives = 3 + (has_unlock(UN_LIFE) ? 1 : 0);
    run_banked = 0; bricks_broken_run = 0;
    wide_t = fire_t = slow_t = magnet_t = laser_t = shield_t = starpu_t = 0; drop_dry = 0;
    shield_charges = has_unlock(UN_SHIELD) ? 1 : 0;
    paddle_half = has_unlock(UN_WIDE) ? 0.40f : 0.30f;
    memset(parts, 0, sizeof(parts)); memset(shards, 0, sizeof(shards));
    memset(powerups, 0, sizeof(powerups)); memset(lasers, 0, sizeof(lasers));
    memset(ftxt, 0, sizeof(ftxt));
    shock_r = -1; shake_t = flash_t = 0;
}
static void start_level(int lv) {
    level_build(lv);
    memset(parts,0,sizeof(parts)); memset(shards,0,sizeof(shards)); memset(ftxt,0,sizeof(ftxt)); memset(powerups,0,sizeof(powerups)); memset(lasers,0,sizeof(lasers));
    reset_balls_stuck();
    wide_t = fire_t = slow_t = magnet_t = laser_t = starpu_t = 0; lives_at_level_start = lives;
    paddle_half = has_unlock(UN_WIDE) ? 0.40f : 0.30f;
    state = ST_INTRO; state_t = 0; intro_t = 2.4f;
    aud_intensity = 1;
    printf("LEVEL %d %s bricks=%d core=%d\n", lv, LEVEL_NAMES[lv], bricks_left, core_hp);
}
static void level_clear(void) {
    int bonus = 1000 * level;
    int perfect = lives >= lives_at_level_start;
    if (perfect) { bonus += 500 * level; show_banner("PERFECT CLEAR!"); }
    score += bonus;
    ev_nova++; flash_t = 0.6f; shock_r = 10;
    shock_cr = th_ar; shock_cg = th_ag; shock_cb = th_ab;
    explode(CX, CY, 90, th_ar, th_ag, th_ab, 240);
    haptic(47, 0);
    printf("LEVEL CLEAR %d bonus=%d score=%d\n", level, bonus, score);
    if (level >= unlocked_level && unlocked_level < 13) unlocked_level = level + 1;
    if (score > level_best[level]) level_best[level] = score;
    save_meta();
    if (level >= 13) {
        bank_run();
        state = ST_OVER; state_t = 0; aud_intensity = 3;
        show_banner("INFINITE ORC DOWN!");
    } else {
        show_banner("LEVEL CLEAR!");
        start_level(level + 1);
    }
}
static void lose_ball(void) {
    lives--;
    ev_hit++; shake_t = 0.5f; flash_t = 0.4f;
    haptic(52, 0);
    combo = 0;
    printf("LOSE BALL lives=%d\n", lives);
    if (lives < 0) {
        bank_run();
        state = ST_OVER; state_t = 0; aud_intensity = 3;
    } else {
        show_banner("BALL LOST");
        reset_balls_stuck();
        wide_t = fire_t = laser_t = 0;
        paddle_half = has_unlock(UN_WIDE) ? 0.40f : 0.30f;
    }
}
static void apply_powerup(int type) {
    ev_power++; haptic(24, 0);
    char buf[24]; snprintf(buf, sizeof(buf), "%s!", pu_label(type));
    show_banner(buf);
    switch (type) {
    case PU_WIDE: wide_t = 16; paddle_half = 0.46f; break;
    case PU_MULTI: {
        int added = 0;
        for (int i = 0; i < MAX_BALLS && added < 2; i++) if (balls[i].alive && !balls[i].stuck) {
            for (int j = 0; j < MAX_BALLS; j++) if (!balls[j].alive) {
                balls[j] = balls[i];
                float a = (added ? -0.5f : 0.5f);
                float ca = cosf(a), sa = sinf(a);
                float vx = balls[i].vx, vy = balls[i].vy;
                balls[j].vx = vx * ca - vy * sa; balls[j].vy = vx * sa + vy * ca;
                added++; break;
            }
            break;
        }
        if (!added) score += 250;
        break; }
    case PU_LASER: laser_t = 14; break;
    case PU_FIRE: fire_t = 12; break;
    case PU_SLOW: slow_t = 10; break;
    case PU_SHIELD: shield_charges = shield_charges < 2 ? shield_charges + 1 : 2; break;
    case PU_LIFE: lives = lives < 6 ? lives + 1 : 6; break;
    case PU_MAGNET: magnet_t = 16; break;
    case PU_STAR: starpu_t = 12; break;
    case PU_NOVA: {
        ev_nova++; shake_t=fmaxf(shake_t,0.4f); flash_t=fmaxf(flash_t,0.35f);
        shock_r=8; shock_cr=255; shock_cg=240; shock_cb=160;
        for(int ring=0;ring<ring_count;ring++){ int any=0;
          for(int seg=0;seg<ring_segs[ring];seg++) if(bricks[ring][seg].alive&&bricks[ring][seg].kind!=2) any=1;
          if(any){ for(int seg=0;seg<ring_segs[ring];seg++) if(bricks[ring][seg].alive&&bricks[ring][seg].kind!=2) damage_brick(ring,seg,3); break; } }
        break; }
    }
}

// ---------- physics / update ----------
static float ball_speed_now(ball_t *b) {
    float s = b->spd * (slow_t > 0 ? 0.62f : 1.0f);
    return s;
}
static void launch_ball(ball_t *b) {
    if (!b->stuck) return;
    b->stuck = 0;
    float a = paddle_ang + PI_F + (rndf() - 0.5f) * 0.5f; // inward
    float s = ball_speed_now(b);
    b->vx = cosf(a) * s; b->vy = sinf(a) * s;
    ev_dash++; haptic(14, 0);
}
static void fire_lasers(void) {
    if (laser_t <= 0 || laser_cd > 0) return;
    laser_cd = 0.22f;
    for (int side = -1; side <= 1; side += 2) {
        float a = paddle_ang + side * paddle_half * 0.8f;
        for (int i = 0; i < MAX_LASER; i++) if (!lasers[i].alive) {
            lasers[i].alive = 1;
            lasers[i].x = CX + (RIM_R - 8) * cosf(a);
            lasers[i].y = CY + (RIM_R - 8) * sinf(a);
            lasers[i].vx = -cosf(a) * 460; lasers[i].vy = -sinf(a) * 460;
            break;
        }
    }
    ev_zap++;
}
// reflect velocity about normal (nx,ny), renormalize to speed
static void reflect(ball_t *b, float nx, float ny) {
    float dot = b->vx * nx + b->vy * ny;
    b->vx -= 2 * dot * nx; b->vy -= 2 * dot * ny;
    // anti-stall: never leave ball in near-tangential orbit
    float dx=b->x-CX, dy=b->y-CY, d=sqrtf(dx*dx+dy*dy);
    if (d > 30) { float rx=dx/d, ry=dy/d; float rad=b->vx*rx+b->vy*ry; float want0=ball_speed_now(b);
      if (fabsf(rad) < want0*0.20f) { float sgn=rad>=0?1:-1; b->vx += rx*(sgn*want0*0.20f-rad); b->vy += ry*(sgn*want0*0.20f-rad); } }
    float s = sqrtf(b->vx * b->vx + b->vy * b->vy);
    float want = ball_speed_now(b);
    if (s > 0.01f) { b->vx *= want / s; b->vy *= want / s; }
}
static void ball_step(ball_t *b, float dt) {
    if (!b->alive || b->stuck) return;
    float spd = sqrtf(b->vx * b->vx + b->vy * b->vy);
    int sub = (int)(spd * dt / 3.0f) + 1; if (sub > 8) sub = 8;
    float h = dt / sub;
    for (int s = 0; s < sub && b->alive; s++) {
        float px0 = b->x, py0 = b->y;
        b->x += b->vx * h; b->y += b->vy * h;
        float dx = b->x - CX, dy = b->y - CY;
        float d = sqrtf(dx * dx + dy * dy);
        float ang = atan2f(dy, dx); if (ang < 0) ang += TAU_F;
        // core
        if (core_alive && d < 25 + BALL_R) {
            float nx = dx / (d + 0.01f), ny = dy / (d + 0.01f);
            b->x = CX + nx * (25 + BALL_R + 0.5f); b->y = CY + ny * (25 + BALL_R + 0.5f);
            if (bricks_left <= 0) {
                aud_intensity = 2;
                float shield_ang = ang_wrap(ang - game_t * (0.7f + core_phase * 0.45f));
                int shielded = core_phase > 0 && (fabsf(shield_ang) < 0.85f || fabsf(fabsf(shield_ang)-PI_F) < 0.85f);
                if (shielded && fire_t <= 0) {
                    ev_tick++; float_text(b->x, b->y - 12, "CORE SHIELD", 160, 230, 255);
                    reflect(b, nx, ny); continue;
                }
                core_hp -= fire_t > 0 ? 2 : 1;
                int new_phase = core_hp * 3 <= core_max ? 2 : core_hp * 3 <= core_max * 2 ? 1 : 0;
                if (new_phase > core_phase && core_hp > 0) {
                    core_phase = new_phase; ev_nova++; shake_t=fmaxf(shake_t,0.35f);
                    show_banner(core_phase==1?"CORE SHIELD UP!":"CORE ENRAGED!");
                    drop_powerup(ang, 60); haptic(47,0);
                }
                combo++; combo_t = 3; add_score(150, b->x, b->y);
                explode(b->x, b->y, 22, th_ar, th_ag, th_ab, 160);
                shake_t = fmaxf(shake_t, 0.22f); ev_boom++; haptic(47, 60);
                bake_rect(140, 140, 220, 220);
                if (core_hp <= 0) {
                    core_alive = 0; bake_rect(140, 140, 220, 220);
                    explode(CX, CY, 80, 255, 230, 170, 260);
                    if (bricks_left <= 0) { level_clear(); return; }
                    show_banner("CORE DOWN!");
                }
            } else {
                ev_tick++; // armored until bricks cleared
                float_text(b->x, b->y - 12, "ARMORED", 200, 215, 255);
            }
            reflect(b, nx, ny);
            continue;
        }
        // bricks: polar cell lookup
        int hit_brick = 0;
        for (int ring = 0; ring < ring_count; ring++) {
            if (d + BALL_R < ring_r0[ring] || d - BALL_R > ring_r1[ring]) continue;
            int seg = (int)(ang / TAU_F * ring_segs[ring]) % ring_segs[ring];
            // check seg and neighbors for edge cases
            for (int ds = -1; ds <= 1 && !hit_brick; ds++) {
                int sg = (seg + ds + ring_segs[ring]) % ring_segs[ring];
                if (!bricks[ring][sg].alive) continue;
                float a0 = sg * TAU_F / ring_segs[ring];
                float a1 = (sg + 1) * TAU_F / ring_segs[ring];
                // closest point in arc sector to ball center
                float ca = ang < a0 ? a0 : ang > a1 ? a1 : ang;
                // handle wrap sector
                if (sg == ring_segs[ring] - 1 && ang < a0 - PI_F) ca = a1;
                float cr = clampf(d, ring_r0[ring], ring_r1[ring]);
                float qx = CX + cr * cosf(ca), qy = CY + cr * sinf(ca);
                float ex = b->x - qx, ey = b->y - qy;
                float ed = sqrtf(ex * ex + ey * ey);
                if (ed < BALL_R) {
                    hit_brick = 1;
                    int pierce = fire_t > 0 && bricks[ring][sg].kind != 2;
                    if (!pierce) {
                        float nx, ny;
                        if (ed > 0.01f) { nx = ex / ed; ny = ey / ed; }
                        else { nx = dx / (d + 0.01f); ny = dy / (d + 0.01f); }
                        b->x = qx + nx * (BALL_R + 0.4f);
                        b->y = qy + ny * (BALL_R + 0.4f);
                        reflect(b, nx, ny);
                    }
                    damage_brick(ring, sg, fire_t > 0 ? 2 : 1);
                    if (state != ST_PLAY && !attract) return;
                }
            }
            if (hit_brick) break;
        }
        if (hit_brick) continue;
        // paddle / rim
        if (d > RIM_R - BALL_R && (b->vx * dx + b->vy * dy) > 0) {
            float da = fabsf(ang_diff(ang, paddle_ang));
            if (da < paddle_half + 0.035f && d < WALL_R + 6) {
                // paddle bounce with english: offset + paddle velocity steer
                float off = clampf(ang_diff(ang, paddle_ang) / paddle_half, -1, 1);
                float out_ang = ang + PI_F + off * 0.85f + clampf(paddle_vel, -3, 3) * 0.10f;
                // keep from going tangential-dead: enforce inward component
                float inward = cosf(ang_diff(out_ang, ang + PI_F));
                if (inward < 0.35f) out_ang = ang + PI_F + (off >= 0 ? 1 : -1) * 1.15f;
                b->spd = fminf(b->spd * 1.012f + 1.2f, 430.0f);
                float s = ball_speed_now(b);
                b->vx = cosf(out_ang) * s; b->vy = sinf(out_ang) * s;
                b->x = CX + (RIM_R - BALL_R - 1) * cosf(ang);
                b->y = CY + (RIM_R - BALL_R - 1) * sinf(ang);
                combo = 0;
                ev_zap++; haptic(14, 50);
                explode(b->x, b->y, 5, th_ar, th_ag, th_ab, 70);
                if (catching && catch_t > 0) { b->stuck = 1; catch_t = 0; }
                continue;
            }
            if (d > WALL_R) {
                if (shield_charges > 0) {
                    shield_charges--;
                    float nx = -dx / (d + 0.01f), ny = -dy / (d + 0.01f);
                    b->x = CX + (WALL_R - BALL_R - 1) * cosf(ang);
                    b->y = CY + (WALL_R - BALL_R - 1) * sinf(ang);
                    reflect(b, nx, ny);
                    ev_nova++; shield_t = 0.8f; shake_t = fmaxf(shake_t, 0.25f);
                    show_banner("SHIELD SAVE!");
                    haptic(47, 0);
                    continue;
                }
                b->alive = 0;
                explode(b->x, b->y, 26, 255, 120, 110, 170);
                int any = 0;
                for (int i = 0; i < MAX_BALLS; i++) any += balls[i].alive;
                if (!any && !attract) { lose_ball(); return; }
                if (!any && attract) reset_balls_stuck();
                return;
            }
        }
        (void)px0; (void)py0;
    }
}
static void game_update(float dt) {
    game_t += dt;
    if (banner_t > 0) banner_t -= dt;
    if (shake_t > 0) shake_t -= dt;
    if (flash_t > 0) flash_t -= dt;
    if (combo_t > 0) { combo_t -= dt; if (combo_t <= 0) combo = 0; }
    if (wide_t > 0) { wide_t -= dt; if (wide_t <= 0) paddle_half = has_unlock(UN_WIDE) ? 0.40f : 0.30f; }
    if (fire_t > 0) fire_t -= dt;
    if (slow_t > 0) slow_t -= dt;
    if (magnet_t > 0) magnet_t -= dt;
    if (laser_t > 0) laser_t -= dt;
    if (shield_t > 0) shield_t -= dt;
    if (starpu_t > 0) starpu_t -= dt;
    if (laser_cd > 0) laser_cd -= dt;
    if (catch_t > 0) catch_t -= dt;
    if (shock_r >= 0) { shock_r += dt * 340; if (shock_r > 210) shock_r = -1; }
    // paddle critically-damped follow
    float prev = paddle_ang;
    float diff = ang_diff(paddle_target, paddle_ang);
    paddle_ang = ang_wrap(paddle_ang + diff * fminf(1.0f, dt * 22.0f));
    paddle_vel = dt > 0 ? ang_diff(paddle_ang, prev) / dt : 0;
    // attract AI: track nearest outbound ball, launch stuck
    if (attract) {
        ball_t *best = NULL; float bestd = -1;
        for (int i = 0; i < MAX_BALLS; i++) if (balls[i].alive) {
            if (balls[i].stuck) { launch_ball(&balls[i]); continue; }
            float dx = balls[i].x - CX, dy = balls[i].y - CY;
            float d = sqrtf(dx*dx + dy*dy);
            if (d > bestd) { bestd = d; best = &balls[i]; }
        }
        if (best) {
            float dx = best->x - CX, dy = best->y - CY;
            float d = sqrtf(dx*dx + dy*dy) + 0.01f;
            float lead = clampf((RIM_R - d) / 240.0f, 0, 0.5f);
            float px = best->x + best->vx * lead, py = best->y + best->vy * lead;
            paddle_target = atan2f(py - CY, px - CX) + sinf(game_t * 0.7f) * 0.05f;
        }
        if (laser_t > 0) fire_lasers();
    }
    for (int i = 0; i < MAX_BALLS; i++) {
        ball_t *b = &balls[i];
        if (!b->alive) continue;
        if (b->stuck) {
            b->x = CX + (RIM_R - BALL_R - 2) * cosf(paddle_ang);
            b->y = CY + (RIM_R - BALL_R - 2) * sinf(paddle_ang);
        } else ball_step(b, dt);
        if (state != ST_PLAY && !attract) return;
        // trail history
        b->trail_i = (b->trail_i + 1) % 14;
        b->trail_x[b->trail_i] = b->x; b->trail_y[b->trail_i] = b->y;
    }
    // lasers
    for (int i = 0; i < MAX_LASER; i++) if (lasers[i].alive) {
        lasers[i].x += lasers[i].vx * dt; lasers[i].y += lasers[i].vy * dt;
        float dx = lasers[i].x - CX, dy = lasers[i].y - CY;
        float d = sqrtf(dx*dx + dy*dy);
        if (d < 22) { lasers[i].alive = 0; continue; }
        float ang = atan2f(dy, dx); if (ang < 0) ang += TAU_F;
        for (int ring = 0; ring < ring_count; ring++) {
            if (d < ring_r0[ring] || d > ring_r1[ring]) continue;
            int seg = (int)(ang / TAU_F * ring_segs[ring]) % ring_segs[ring];
            if (bricks[ring][seg].alive) {
                damage_brick(ring, seg, 1);
                lasers[i].alive = 0;
            }
            break;
        }
    }
    // powerups drift outward to rim; collect at paddle angle
    for (int i = 0; i < MAX_PU; i++) if (powerups[i].alive) {
        powerup_t *p = &powerups[i];
        if (magnet_t > 0) {
            float da = ang_diff(paddle_ang, p->ang);
            p->ang += clampf(da, -dt * 1.6f, dt * 1.6f);
        }
        p->rad += p->vr * dt;
        if (p->rad >= RIM_R - 6) {
            p->alive = 0;
            if (fabsf(ang_diff(p->ang, paddle_ang)) < paddle_half + 0.10f) {
                if (!attract) apply_powerup(p->type);
                else { laser_t = 8; }
            }
        }
    }
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        p->life -= dt; if (p->life <= 0) { p->alive = 0; continue; }
        float dr = 1.0f - p->drag * dt; if(dr<0)dr=0;
        p->vx *= dr; p->vy *= dr;
        p->x += p->vx * dt; p->y += p->vy * dt;
    }
    for (int i = 0; i < MAX_SHARD; i++) if (shards[i].alive) {
        shard_t *s = &shards[i];
        s->life -= dt; if (s->life <= 0) { s->alive = 0; continue; }
        s->vy += 150 * dt; // gravity settle
        s->x += s->vx * dt; s->y += s->vy * dt; s->ang += s->rot * dt;
    }
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) {
        ftxt[i].life -= dt; ftxt[i].y -= dt * 26;
    }
}

// ---------- render ----------
static void panel(int x, int y, int w, int h) {
    for (int j = y; j < y + h; j++) span(j, x, x + w - 1, C(8, 12, 26));
    if (qlevel == 2) return;
    glow_line(x, y, x + w, y, th_ar, th_ag, th_ab, 0.65f);
    glow_line(x, y + h, x + w, y + h, th_ar, th_ag, th_ab, 0.65f);
    glow_line(x, y, x, y + h, th_ar, th_ag, th_ab, 0.65f);
    glow_line(x + w, y, x + w, y + h, th_ar, th_ag, th_ab, 0.65f);
}
static void draw_gear(int cx, int cy) {
    for (int k = 0; k < 8; k++) {
        float a = k * TAU_F / 8;
        glow_line(cx + 7*cosf(a), cy + 7*sinf(a), cx + 12*cosf(a), cy + 12*sinf(a), 170, 210, 240, 0.8f);
    }
    ring_glow(cx, cy, 7, 3, 170, 210, 240, 0.9f);
    disc(cx, cy, 2.5f, C(220, 240, 255));
}
// machined paddle: sector scan, brushed metal / carbon / gold / ice / void
static void draw_paddle(float t) {
    if (qlevel < 2)
        arc_glow(CX, CY, RIM_R, paddle_ang - paddle_half, paddle_ang + paddle_half,
                 th_ar, th_ag, th_ab, 0.55f);
    if (qlevel == 0)
        arc_glow(CX, CY, RIM_R - 11, paddle_ang - paddle_half * 0.92f, paddle_ang + paddle_half * 0.92f,
                 th_ar, th_ag, th_ab, 0.30f);
    float half = paddle_half;
    float r0 = RIM_R - 9, r1 = RIM_R + 8;
    int sr = 225, sg = 232, sb = 245;
    if (skin_id == 1) { sr = 240; sg = 186; sb = 72; }
    else if (skin_id == 2) { sr = 150; sg = 220; sb = 255; }
    else if (skin_id == 3) { sr = 66; sg = 58; sb = 96; }
    float pulse = 0.8f + 0.2f * sinf(t * 5);
    int steps = (int)(2 * half * RIM_R) + 1;
    for (int i = 0; i <= steps; i++) {
        float da = -half + 2 * half * i / steps;
        float ang = paddle_ang + da;
        float ca = fast_cos(ang), sa = fast_sin(ang);
        float u = da / half;
        float cap = clampf((half + 0.02f - fabsf(da)) / 0.04f, 0, 1);
        float sh0 = clampf(0.5f + 0.5f * (ca * LX + sa * LY), 0, 1); float sheen = sh0*sh0*(0.6f+0.4f*sh0);
        float brush = 0.82f + 0.18f * fast_sin(da * RIM_R * 2.2f);
        for (int j = 0; j <= 17; j++) {
            float v = j / 17.0f;
            float rad = r0 + (r1 - r0) * v;
            int x = (int)(CX + rad * ca), y = (int)(CY + rad * sa);
            if ((unsigned)x >= W || (unsigned)y >= H) continue;
            float edge = clampf(fminf(v, 1 - v) / 0.16f, 0, 1);
            float cov = cap * (0.25f + 0.75f * edge);
            float crown = fast_sin(v * PI_F);
            float mul = (0.42f + 1.05f * crown) * brush * (0.62f + 0.85f * sheen);
            float r = sr * mul, g = sg * mul, b = sb * mul;
            if (skin_id == 0) {
                float weave = ((i / 3) + (int)(v * 5)) & 1 ? 0.92f : 1.05f;
                r *= weave; g *= weave; b *= weave;
            }
            if (v < 0.14f || v > 0.86f) {
                float f = (v < 0.14f ? 1 - v / 0.14f : (v - 0.86f) / 0.14f) * pulse;
                r += th_ar * f * 1.6f; g += th_ag * f * 1.6f; b += th_ab * f * 1.6f;
            }
            if (fabsf(u) < 0.07f && v > 0.3f && v < 0.7f) { r += 90; g += 90; b += 100; }
            uint16_t c = grade_px(r, g, b, x, y);
            if (cov >= 0.98f) g_fb[y * W + x] = c;
            else {
                int r1c,g1c,b1c,r2c,g2c,b2c;
                unpack(c, &r1c,&g1c,&b1c); unpack(g_fb[y*W+x], &r2c,&g2c,&b2c);
                g_fb[y * W + x] = C((int)(r2c+(r1c-r2c)*cov), (int)(g2c+(g1c-g2c)*cov), (int)(b2c+(b1c-b2c)*cov));
            }
        }
    }
    // laser cannons
    if (laser_t > 0) for (int side = -1; side <= 1; side += 2) {
        float a = paddle_ang + side * half * 0.8f;
        float x = CX + (RIM_R - 10) * cosf(a), y = CY + (RIM_R - 10) * sinf(a);
        disc(x, y, 4.5f, C(60, 66, 80));
        disc(x - 1, y - 1, 2.0f, C(255, 90, 90));
        glow_blit(x, y, 0.5f, 255, 70, 70, 0.7f);
    }
}
static void pu_color(int type, int *r, int *g, int *b) {
    static const int C_[PU_COUNT][3] = {
        {90,220,255},{255,220,90},{255,80,80},{255,140,40},
        {140,160,255},{90,255,170},{255,120,200},{200,140,255},
        {255,240,160},{255,255,120} };
    *r=C_[type][0]; *g=C_[type][1]; *b=C_[type][2];
}
static void render_scene(float t) {
    memcpy(g_fb, scene_fb, W * H * 2);
    // twinkling parallax stars over bake
    for (int i = 0; i < (qlevel == 0 ? 70 : 24); i++) {
        float a = stars[i].ang + t * 0.004f;
        int x = (int)(CX + stars[i].rad * fast_cos(a)), y = (int)(CY + stars[i].rad * fast_sin(a));
        int br = (int)(26 + 40 * (0.5f + 0.5f * fast_sin(t * 2.2f + stars[i].tw)));
        add_px(x, y, br, br, br + 16);
    }
    // core glow pulse (dynamic over bake)
    if (core_alive) {
        float pulse = 0.55f + 0.25f * sinf(t * 3.2f);
        if (bricks_left <= 0) pulse = 0.9f + 0.4f * sinf(t * 7);
        if (qlevel == 0) glow_blit(CX, CY, 1.35f, th_br, th_bg, th_bb, pulse * 0.55f);
    }
    if (core_alive && bricks_left <= 0 && core_phase > 0) {
        float sa = game_t * (0.7f + core_phase * 0.45f);
        arc_glow(CX, CY, 39, sa-0.85f, sa+0.85f, 120, 220, 255, 0.95f);
        arc_glow(CX, CY, 39, sa+PI_F-0.85f, sa+PI_F+0.85f, 120, 220, 255, 0.95f);
    }
    // shield rim
    if (shield_charges > 0 || shield_t > 0) {
        float a = shield_t > 0 ? 1.0f : 0.45f + 0.15f * sinf(t * 4);
        ring_glow(CX, CY, WALL_R - 2, 2.6f, 90, 255, 170, a);
    }
    // powerup capsules: glass pill with letter
    for (int i = 0; i < MAX_PU; i++) if (powerups[i].alive) {
        powerup_t *p = &powerups[i];
        float x = CX + p->rad * cosf(p->ang), y = CY + p->rad * sinf(p->ang);
        int r, g, b; pu_color(p->type, &r, &g, &b);
        glow_blit(x, y, 0.85f, r, g, b, 0.75f);
        disc(x, y, 10, C(r / 3, g / 3, b / 3));
        ring_glow(x, y, 10, 2.2f, r, g, b, 0.95f);
        disc(x - 3, y - 4, 3.2f, C(255, 255, 255));
        char s[2] = { pu_label(p->type)[0], 0 };
        draw_text_c((int)x, (int)y - 3, s, 1, 255, 255, 255);
    }
    // lasers
    for (int i = 0; i < MAX_LASER; i++) if (lasers[i].alive) {
        float x = lasers[i].x, y = lasers[i].y;
        float m = sqrtf(lasers[i].vx*lasers[i].vx + lasers[i].vy*lasers[i].vy) + 0.01f;
        glow_line(x, y, x - lasers[i].vx / m * 16, y - lasers[i].vy / m * 16, 255, 70, 70, 1.0f);
        glow_blit(x, y, 0.45f, 255, 90, 90, 0.8f);
    }
    draw_paddle(t);
    // balls + trails
    for (int i = 0; i < MAX_BALLS; i++) if (balls[i].alive) {
        ball_t *b = &balls[i];
        int comet = has_unlock(UN_TRAIL) || fire_t > 0;
        for (int k = 1; k < 14; k++) {
            int idx = (b->trail_i - k + 28) % 14;
            float f = 1.0f - k / 14.0f;
            if (comet && qlevel == 0) glow_blit(b->trail_x[idx], b->trail_y[idx], 0.28f + 0.5f * f,
                                 fire_t > 0 ? 255 : th_ar, fire_t > 0 ? 130 : th_ag,
                                 fire_t > 0 ? 40 : th_ab, 0.34f * f);
            else add_px((int)b->trail_x[idx], (int)b->trail_y[idx],
                        (int)(th_ar * 0.3f * f), (int)(th_ag * 0.3f * f), (int)(th_ab * 0.3f * f));
        }
        ball_blit(b->x, b->y, fire_t > 0);
        if (b->stuck && !attract && ((int)(t * 2) & 1))
            draw_text_c(180, 306, "TAP TO LAUNCH", 2, 255, 240, 190);
    }
    // shards (glass fragments with specular edge)
    for (int i = 0; i < MAX_SHARD; i++) if (shards[i].alive) {
        shard_t *s = &shards[i];
        float f = clampf(s->life * 1.6f, 0, 1);
        float sz = 5.5f * f + 1.5f;
        float xs[3], ys[3];
        for (int k = 0; k < 3; k++) {
            float a = s->ang + k * TAU_F / 3;
            xs[k] = s->x + sz * cosf(a); ys[k] = s->y + sz * sinf(a);
        }
        poly_fill(xs, ys, 3, C((int)(s->r * 0.8f * f), (int)(s->g * 0.8f * f), (int)(s->b * 0.8f * f)));
        poly_glow(xs, ys, 3, (int)(s->r * f), (int)(s->g * f), (int)(s->b * f), 0.45f);
    }
    // particles additive
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        float f = clampf(p->life * 1.8f, 0, 1);
        int r = (int)(p->r * f), g = (int)(p->g * f), b = (int)(p->b * f);
        int x = (int)p->x, y = (int)p->y;
        add_px(x, y, r, g, b);
        if (p->size > 1.6f && qlevel == 0) {
            add_px(x+1, y, r/2, g/2, b/2); add_px(x-1, y, r/2, g/2, b/2);
            add_px(x, y+1, r/2, g/2, b/2); add_px(x, y-1, r/2, g/2, b/2);
        }
    }
    if (shock_r >= 0) ring_glow(CX, CY, shock_r, 7, shock_cr, shock_cg, shock_cb,
                                 clampf(1.2f - shock_r / 190.0f, 0, 1));
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) {
        float f = clampf(ftxt[i].life, 0, 1);
        draw_text_c((int)ftxt[i].x, (int)ftxt[i].y, ftxt[i].txt, 2,
                    (int)(ftxt[i].r*f), (int)(ftxt[i].g*f), (int)(ftxt[i].b*f));
    }
    if (flash_t > 0) {
        float f = clampf(flash_t * 1.6f, 0, 0.55f);
        for (int y = 0; y < H; y += 2)
            for (int x = 0; x < W; x += 2)
                add_px(x, y, (int)(255*f), (int)(240*f), (int)(220*f));
    }
    if (shake_t > 0) { // cheap shake: offset copy rows
        int off = (int)(sinf(t * 95) * shake_t * 9);
        if (off) {
            static uint16_t rowbuf[W];
            for (int y = 0; y < H; y++) {
                int sy = y + off;
                if (sy < 0 || sy >= H) continue;
                memcpy(rowbuf, &g_fb[sy * W], W * 2);
                memcpy(&g_fb[y * W], rowbuf, W * 2);
            }
        }
    }
}
static void draw_hud(float t) {
    char buf[48];
    snprintf(buf, sizeof(buf), "%d", score);
    draw_text_c(181, 15, buf, 3, 20, 30, 50);
    draw_text_c(180, 14, buf, 3, 240, 248, 255);
    snprintf(buf, sizeof(buf), "LV%d %s", level, LEVEL_NAMES[level]);
    draw_text_c(180, 40, buf, 1, th_ar, th_ag, th_ab);
    // lives as chrome pips top-left arc, bricks left top-right
    for (int i = 0; i < lives && i < 7; i++) {
        float a = -2.35f + i * 0.16f;
        float x = CX + 150 * cosf(a), y = CY + 150 * sinf(a);
        disc(x, y, 6, C(210, 220, 235)); disc(x - 2, y - 2, 2, C(255,255,255));
    }
    snprintf(buf, sizeof(buf), "%d", bricks_left);
    draw_text_c(300, 96, buf, 2, 200, 225, 255);
    draw_text_c(300, 112, "LEFT", 1, 140, 175, 215);
    if (combo >= 4) {
        int mult = 1 + combo / 8; if (mult > 8) mult = 8;
        snprintf(buf, sizeof(buf), "%d COMBO x%d", combo, mult);
        draw_text_c(180, 56, buf, 2, 255, 214, 90);
        rect(130, 74, (int)(100 * clampf(combo_t / 3.0f, 0, 1)), 4, C(255, 190, 70));
    }
    // active effects line
    buf[0] = 0;
    if (wide_t > 0) strcat(buf, "WIDE ");
    if (laser_t > 0) strcat(buf, "LASER ");
    if (fire_t > 0) strcat(buf, "FIRE ");
    if (slow_t > 0) strcat(buf, "SLOW ");
    if (magnet_t > 0) strcat(buf, "MAGNET ");
    if (shield_charges > 0) { char s2[24]; snprintf(s2, sizeof(s2), "SHIELDx%d", shield_charges); strcat(buf, s2); }
    if (starpu_t > 0) strcat(buf, "STARx2 ");
    if (buf[0]) draw_text_c(180, 326, buf, 1, 150, 255, 200);
    { float timers[6]={wide_t,laser_t,fire_t,slow_t,magnet_t,starpu_t}; float full[6]={16,14,12,10,16,12};
      int tc[6][3]={{90,220,255},{255,80,80},{255,140,40},{140,160,255},{200,140,255},{255,255,120}};
      int bx=132; for(int i=0;i<6;i++) if(timers[i]>0){ rect(bx,336,22,4,C(35,45,65));
        rect(bx,336,(int)(22*clampf(timers[i]/full[i],0,1)),4,C(tc[i][0],tc[i][1],tc[i][2])); bx+=26; } }
    if (core_alive && bricks_left <= 0) { char cb[24]; snprintf(cb,sizeof(cb),"CORE %d/%d",core_hp,core_max);
      draw_text_c(180,82,cb,1,255,190,140);
      rect(140,92,80,4,C(60,35,35)); rect(140,92,80*core_hp/core_max,4,C(255,150,80)); }
    if (banner_t > 0) {
        float f = clampf(banner_t, 0, 1);
        draw_text_c(181, 97, banner, 3, 0, 0, 0);
        draw_text_c(180, 96, banner, 3, (int)(255*f), (int)(236*f), (int)(170*f));
    }
    (void)t;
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
    char buf[56];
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
    if (unl_arm && t < unl_arm_t) draw_text_c(180, 306, "TAP AGAIN TO BUY", 2, 255, 200, 90);
    else draw_text_c(180, 306, "KNOB SCROLL  TAP BUY  GEAR BACK", 1, 160, 200, 240);
}
static void render_ui(float t) {
    char buf[64];
    if (state == ST_UNLOCKS) {
        draw_unlocks(t);
    } else if (state == ST_TITLE) {
        draw_text_c(182, 42, "RINGBREAK", 4, 10, 16, 34);
        draw_text_c(181, 41, "RINGBREAK", 4, th_br / 2, th_bg / 2, th_bb / 2);
        draw_text_c(180, 40, "RINGBREAK", 4, 245, 250, 255);
        snprintf(buf, sizeof(buf), "LEVEL %d/13  BANK %d  UNLOCKS %d/%d",
                 unlocked_level, bank_points, unlocks_owned(), UN_COUNT);
        draw_text_c(180, 82, buf, 1, 255, 224, 150);
        int nc = next_unlock_cost();
        if (nc >= 0) {
            snprintf(buf, sizeof(buf), "NEXT UNLOCK %d PTS", nc);
            draw_text_c(180, 96, buf, 1, 170, 220, 255);
        }
        snprintf(buf, sizeof(buf), "< LV%d %s >", sel_level, LEVEL_NAMES[sel_level]);
        draw_text_c(180, 112, buf, 2, 190, 255, 220);
        if (level_best[sel_level] > 0) {
            snprintf(buf, sizeof(buf), "BEST %d", level_best[sel_level]);
            draw_text_c(180, 132, buf, 1, 200, 200, 160);
        }
        rect(118, 146, 124, 30, C(50, 38, 10));
        rect(118, 146, 124, 2, C(255, 200, 80));
        draw_text_c(180, 152, "UNLOCKS", 3, 255, 224, 120);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 190, "TAP TO START", 3, 255, 240, 170);
        snprintf(buf, sizeof(buf), "HI %d", hi_score);
        draw_text_c(180, 216, buf, 2, 255, 214, 90);
        panel(48, 238, 264, 96);
        draw_text_c(180, 248, "KNOB - PADDLE 360", 2, 220, 240, 255);
        draw_text_c(180, 268, "TAP LAUNCH / LASER", 2, 160, 230, 255);
        draw_text_c(180, 288, "HOLD - MAGNET CATCH", 2, 255, 200, 120);
        { static const char *tips[4]={"NOVA CLEARS RING","STAR DOUBLES SCORE","CORE SHIELD HAS GAPS","PERFECT = BONUS"};
          draw_text_c(180, 308, tips[((int)(t/3))&3], 2, 210, 180, 255); }
    } else if (state == ST_INTRO) {
        // level intro art card
        float f = clampf(intro_t / 0.5f, 0, 1) * clampf((2.4f - intro_t) / 0.4f, 0, 1);
        glow_blit(CX, 150, 2.6f, th_br, th_bg, th_bb, 0.5f * f);
        snprintf(buf, sizeof(buf), "LEVEL %d", level);
        draw_text_c(180, 104, buf, 3, (int)(200*f), (int)(225*f), (int)(255*f));
        draw_text_c(181, 135, LEVEL_NAMES[level], 4, 0, 0, 0);
        draw_text_c(180, 134, LEVEL_NAMES[level], 4, (int)(255*f), (int)(240*f), (int)(210*f));
        snprintf(buf, sizeof(buf), "%d BRICKS - CORE %d HP", bricks_left, core_hp);
        draw_text_c(180, 172, buf, 2, (int)(170*f), (int)(215*f), (int)(255*f));
        draw_text_c(180, 196, "TAP TO LAUNCH", 2, (int)(255*f), (int)(224*f), (int)(150*f));
    } else if (state == ST_PLAY) {
        draw_hud(t);
    } else if (state == ST_OVER) {
        panel(45, 92, 270, 180);
        draw_text_c(180, 108, lives < 0 ? "GAME OVER" : "YOU WIN!", 4, 255, 150, 130);
        snprintf(buf, sizeof(buf), "SCORE %d", score);
        draw_text_c(180, 152, buf, 3, 240, 250, 255);
        snprintf(buf, sizeof(buf), "LEVEL %d  BRICKS %d  COMBO %d", level, bricks_broken_run, combo_best);
        draw_text_c(180, 184, buf, 1, 170, 210, 255);
        snprintf(buf, sizeof(buf), "+%d PTS BANKED  BANK %d", score, bank_points);
        draw_text_c(180, 202, buf, 1, 255, 224, 150);
        int nc2 = next_unlock_cost();
        if (nc2 >= 0 && bank_points >= nc2)
            draw_text_c(180, 216, "NEW UNLOCK AVAILABLE!", 1, 140, 255, 170);
        snprintf(buf, sizeof(buf), "HI %d", hi_score);
        draw_text_c(180, 232, buf, 2, 255, 214, 90);
        if (state_t > 1.2f && ((int)(t * 1.6f) & 1))
            draw_text_c(180, 252, "TAP TO RETRY", 2, 220, 245, 255);
    }
    if (!settings_open) draw_gear(296, 68);
    if (settings_open) draw_settings();
    if (t < osd_until) draw_text_c(180, 330, osd_text, 2, 255, 236, 170);
}

// ---------- input / state ----------
#define KC_ENC_SIGN (-1)
static float knob_gain(float det_per_sec) {
    if (det_per_sec <= 15.0f) return 1.0f;
    float g = 1.0f + (det_per_sec - 15.0f) / 55.0f;
    return g > 1.8f ? 1.8f : g;
}
#ifndef RINGBREAK_HOST
static void save_settings(void);
static int goto_launcher(void);
static void set_brightness(int pct);
#else
static void save_settings(void) {}
static void save_meta(void) {}
static int goto_launcher(void) { return 0; }
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
#endif
static void start_game(void) {
    attract = 0;
    reset_run();
    start_level(sel_level);
    printf("START level=%d\n", sel_level);
}
static void to_title(void) {
    attract = 1; state = ST_TITLE; state_t = 0; aud_intensity = 0;
    level_build(sel_level);
    reset_run(); reset_balls_stuck();
    lives = 3;
}
static float hold_t;
static void handle_input(int detents, float knob_steps, int touching, int tx, int ty,
                         int touch_edge, float dt, float t) {
    if (touch_edge) {
        int dx = tx - 296, dy = ty - 68;
        if (dx * dx + dy * dy < 28 * 28) {
            if (state == ST_UNLOCKS && !settings_open) {
                to_title(); ev_tick++; buzz(1175, 40); return;
            }
            settings_open = !settings_open;
            ev_tick++; buzz(1319, 40);
            if (!settings_open) save_settings();
            return;
        }
    }
    if (settings_open) {
        if (detents) {
            aud_vol_pct += detents * 10;
            if (aud_vol_pct < 0) aud_vol_pct = 0;
            if (aud_vol_pct > 100) aud_vol_pct = 100;
        }
        if (touch_edge) {
            if (ty > 100 && ty < 136) { // volume -/+
                aud_vol_pct += tx < 180 ? -10 : 10;
                if (aud_vol_pct < 0) aud_vol_pct = 0;
                if (aud_vol_pct > 100) aud_vol_pct = 100;
            } else if (ty >= 136 && ty < 162) aud_mode = (aud_mode + 1) % 3;
            else if (ty >= 162 && ty < 188) buzzer_on = !buzzer_on;
            else if (ty >= 188 && ty < 214) {
                bright_pct += tx < 180 ? -10 : 10;
                if (bright_pct < 20) bright_pct = 20;
                if (bright_pct > 100) bright_pct = 100;
                set_brightness(bright_pct);
            } else if (ty >= 214 && ty < 252 && tx > 100 && tx < 260) {
                save_settings();
                if (!goto_launcher()) osd("NO LAUNCHER", t);
            } else if (ty >= 252) { settings_open = 0; save_settings(); }
            ev_tick++;
        }
        return;
    }
    if (touching) hold_t += dt; else hold_t = 0;
    catching = touching && hold_t > 0.28f;
    if (catching && catch_t <= 0) catch_t = 1.2f; // magnet window while held
    switch (state) {
    case ST_TITLE:
        if (detents) {
            sel_level += detents;
            if (sel_level < 1) sel_level = 1;
            if (sel_level > unlocked_level) sel_level = unlocked_level;
            ev_tick++; haptic(14, 60);
            level_build(sel_level); // live theme preview behind title
            reset_balls_stuck();
        }
        paddle_target = ang_wrap(paddle_target + knob_steps * (TAU_F / 30.0f) * 0.25f);
        if (touch_edge) {
            if (tx > 110 && tx < 250 && ty > 140 && ty < 184) {
                state = ST_UNLOCKS; state_t = 0; unl_arm = 0; ev_tick++;
            } else if (state_t > 0.4f) start_game();
        }
        break;
    case ST_UNLOCKS:
        if (detents) {
            unl_sel += detents;
            if (unl_sel < 0) unl_sel = 0;
            if (unl_sel >= UN_COUNT) unl_sel = UN_COUNT - 1;
            unl_arm = 0; ev_tick++; haptic(14, 60);
        }
        if (touch_edge) {
            int idx = unl_sel;
            if (has_unlock(idx)) {
                if (idx >= UN_SKIN_GOLD) {
                    skin_id = idx - UN_SKIN_GOLD + 1;
                    save_meta(); ev_power++; osd("SKIN EQUIPPED", t);
                }
            } else if (bank_points < UN_COST[idx]) {
                buzz(220, 160); osd("NEED MORE PTS", t);
            } else if (unl_arm && t < unl_arm_t) {
                bank_points -= UN_COST[idx];
                unlock_mask |= 1 << idx;
                if (idx >= UN_SKIN_GOLD) skin_id = idx - UN_SKIN_GOLD + 1;
                unl_arm = 0; save_meta(); ev_power++; haptic(47, 0);
                osd("UNLOCKED!", t);
                printf("UNLOCK %s bank=%d\n", UN_NAMES[idx], bank_points);
            } else { unl_arm = 1; unl_arm_t = t + 3.0f; ev_tick++; }
        }
        break;
    case ST_INTRO:
        paddle_target = ang_wrap(paddle_target + knob_steps * (TAU_F / 30.0f));
        if (touch_edge || intro_t <= 0) {
            state = ST_PLAY; state_t = 0;
            for (int i = 0; i < MAX_BALLS; i++) launch_ball(&balls[i]);
        }
        break;
    case ST_PLAY:
        paddle_target = ang_wrap(paddle_target + knob_steps * (TAU_F / 30.0f));
        if (touch_edge) {
            int launched = 0;
            for (int i = 0; i < MAX_BALLS; i++)
                if (balls[i].alive && balls[i].stuck) { launch_ball(&balls[i]); launched = 1; }
            if (!launched && laser_t > 0) fire_lasers();
        }
        break;
    case ST_OVER:
        if (touch_edge && state_t > 1.2f) to_title();
        break;
    }
}
static void state_update(float dt) {
    state_t += dt;
    if (slowmo_t > 0) { slowmo_t -= dt; if (slowmo_t <= 0) timescale = 1.0f; }
    if (state == ST_INTRO) intro_t -= dt;
    // slow-mo final brick drama
    if (state == ST_PLAY && bricks_left == 1 && !core_alive) timescale = 0.55f;
    else if (slowmo_t <= 0) timescale = 1.0f;
}
#ifndef RINGBREAK_HOST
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
    if (nvs_open("ringbreak", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_score = v;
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
    if (nvs_open("ringbreak", NVS_READWRITE, &h) == ESP_OK) {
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
    if (nvs_open("ringbreak", NVS_READWRITE, &h) == ESP_OK) {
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
    printf("\n=== RINGBREAK knob arena shooter ===\n");
    printf("Controls: knob=paddle 360, tap=launch/laser, hold=magnet catch, gear=settings\n");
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
    scene_fb = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    if (!fb[0]) fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    if (!fb[1]) fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    printf("Framebuffers %p %p bg %p heap_psram_free=%u heap_int_free=%u\n",
           fb[0], fb[1], bg_fb,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    stars_init();
    glow_sprite_bake();
    level = sel_level;
    level_build(sel_level);
    lcd_init();
    buzzer_init();
    i2c_init();
    launcher_escape_check(); // touch-held-at-boot -> factory launcher
    encoder_init();
    xTaskCreatePinnedToCore(haptic_task, "haptic", 4096, NULL, 3, &hap_task_handle, 1);
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);
    attract = 1;
    reset_run();
    reset_balls_stuck();
    lives = 3;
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
        if (render_ema > 11.0f && qlevel < 2 && q_cooldown == 0) {
            qlevel++; q_cooldown = 60; q_up_frames = 0;
            printf("QUALITY down q=%d render_ema=%.2f\n", qlevel, render_ema);
        } else if (render_ema < 6.5f && qlevel > 0) {
            if (++q_up_frames > 180 && q_cooldown == 0) {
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
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f render_ms avg=%.2f max=%.2f pushwait_ms=%.2f pushdma_ms=%.2f q=%d state=%d level=%d score=%d lives=%d bricks=%d balls=%d parts=%d combo=%d shield=%d core=%d lv=%d bank=%d det_s=%.0f enc_total=%ld enc_rate=%lu gain=%.2f touch_int=%lu audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max,
                   render_ms_sum / frames, render_ms_max,
                   pushwait_ms_sum / frames, pushdma_ms_sum / frames, qlevel,
                   state, level, score, lives, bricks_left, balls[0].alive+balls[1].alive+balls[2].alive,
                   0, combo, shield_charges, core_hp, level, bank_points,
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
        int x = i % W, y = i / W;
        float dx = x - CX, dy = y - CY;
        if (dx * dx + dy * dy > 179.0f * 179.0f) { r = g = b = 0; }
        fputc(r, f); fputc(g, f); fputc(b, f);
    }
    fclose(f);
    printf("wrote %s\n", path);
}
int main(void) {
    g_fb = malloc(W * H * 2); bg_fb = malloc(W * H * 2); scene_fb = malloc(W * H * 2);
    stars_init(); glow_sprite_bake(); audio_engine_init();
    hi_score = 48250; bank_points = 7300; unlocked_level = 6; sel_level = 1;
    float dt = 1.0f / 60.0f, t = 0;
    // title attract
    attract = 1; level_build(1); reset_run(); reset_balls_stuck(); lives = 3;
    state = ST_TITLE; aud_intensity = 0;
    for (int i = 0; i < 360; i++) { t += dt; state_update(dt); game_update(dt); }
    flash_t = shake_t = 0; render_scene(t); render_ui(t);
    write_ppm("ringbreak-title.ppm");
    printf("title bricks=%d score=%d\n", bricks_left, score);
    // gameplay level 5 gold, scripted: attract AI drives, effects on
    attract = 1; level_build(5); reset_run(); reset_balls_stuck(); lives = 4;
    state = ST_PLAY; score = 18400; combo = 11; combo_t = 2.5f;
    laser_t = 10; shield_charges = 1; wide_t = 12; paddle_half = 0.46f;
    for (int i = 0; i < 540; i++) { t += dt; state_update(dt); game_update(dt); }
    // force an explosion moment for screenshot
    break_brick(0, 3, 0); break_brick(1, 5, 0);
    for (int i = 0; i < 7; i++) { t += dt; game_update(dt); }
    flash_t = shake_t = 0; render_scene(t); render_ui(t);
    write_ppm("ringbreak-gameplay.ppm");
    printf("gameplay bricks=%d score=%d balls=%d\n", bricks_left, score,
           balls[0].alive+balls[1].alive+balls[2].alive);
    // explosion close: explosive brick chain level 10
    attract = 1; level_build(10); reset_run(); reset_balls_stuck(); lives = 3;
    state = ST_PLAY; score = 36100; combo = 17; combo_t = 2.8f; fire_t = 8;
    for (int i = 0; i < 240; i++) { t += dt; game_update(dt); }
    // find explosive and break it
    for (int ring = 0; ring < ring_count; ring++)
        for (int seg = 0; seg < ring_segs[ring]; seg++)
            if (bricks[ring][seg].alive && bricks[ring][seg].kind == 3) {
                bricks[ring][seg].hp = 1; damage_brick(ring, seg, 1); ring = 99; break;
            }
    for (int i = 0; i < 9; i++) { t += dt; game_update(dt); }
    flash_t = 0; shake_t = 0; render_scene(t); render_ui(t);
    write_ppm("ringbreak-explosion.ppm");
    printf("explosion bricks=%d score=%d\n", bricks_left, score);
    // level intro card
    attract = 0; start_level(4); intro_t = 1.8f;
    for (int i = 0; i < 30; i++) { t += dt; game_update(dt); }
    render_scene(t); render_ui(t);
    write_ppm("ringbreak-level.ppm");
    // improvement tests: levels 11-13, nova/star, core phase
    for(int lv=11;lv<=13;lv++){ level_build(lv); printf("level%d %s bricks=%d core=%d\n",lv,LEVEL_NAMES[lv],bricks_left,core_hp); if(bricks_left<=0) return 2; }
    attract=0; level_build(11); reset_run(); state=ST_PLAY; lives=3; lives_at_level_start=3;
    apply_powerup(PU_STAR); if(starpu_t<=0) return 3;
    int before=bricks_left; apply_powerup(PU_NOVA); printf("nova bricks %d->%d star=%.0f\n",before,bricks_left,starpu_t);
    if(bricks_left>=before) return 4;
    // render new title/gameplay shots
    attract=1; level_build(12); reset_run(); reset_balls_stuck(); state=ST_TITLE; sel_level=12;
    for(int i=0;i<240;i++){t+=dt;game_update(dt);} flash_t=shake_t=0; render_scene(t); render_ui(t);
    write_ppm("ringbreak-title.ppm");
    attract=1; level_build(13); reset_run(); reset_balls_stuck(); state=ST_PLAY; score=52000; combo=20; combo_t=2.5f; starpu_t=9;
    for(int i=0;i<360;i++){t+=dt;game_update(dt);} flash_t=shake_t=0; render_scene(t); render_ui(t);
    write_ppm("ringbreak-gameplay.ppm");
    // physics soak: attract 60s sim, count lost/reset, ensure no NaN/stuck
    attract = 1; level_build(3); reset_run(); reset_balls_stuck(); lives = 99;
    state = ST_PLAY;
    int nan = 0;
    for (int i = 0; i < 3600; i++) {
        t += dt; game_update(dt);
        for (int j = 0; j < MAX_BALLS; j++) if (balls[j].alive) {
            if (balls[j].x != balls[j].x || balls[j].y != balls[j].y) nan++;
            float dx = balls[j].x - CX, dy = balls[j].y - CY;
            if (dx*dx + dy*dy > 200.0f*200.0f) nan++;
        }
        if (state == ST_INTRO) { state = ST_PLAY; for (int j=0;j<MAX_BALLS;j++) launch_ball(&balls[j]); }
    }
    printf("soak60s bricks=%d score=%d level=%d nan=%d %s\n", bricks_left, score, level, nan,
           nan ? "FAIL" : "PASS");
    // render bench
    attract = 1; level_build(6); reset_run(); reset_balls_stuck(); state = ST_PLAY;
    for (int i = 0; i < 120; i++) { t += dt; game_update(dt); }
    explode(CX, CY, 200, 255, 180, 90, 200);
    extern long clock(void);
    double bench = 0;
    for (int i = 0; i < 600; i++) {
        t += dt; game_update(dt);
        long c0 = clock(); flash_t = shake_t = 0; render_scene(t); render_ui(t);
        bench += (double)(clock() - c0) * 1000.0 / 1000000.0;
    }
    printf("host render bench avg=%.3f ms/frame (x86)\n", bench / 600);
    static float abuf[24000];
    aud_mode = 0; aud_intensity = 1; ev_boom++; ev_zap++; ev_tick++;
    audio_render(abuf, 24000);
    float peak = 0, rms = 0;
    for (int i = 0; i < 24000; i++) { float a = fabsf(abuf[i]); if (a > peak) peak = a; rms += abuf[i]*abuf[i]; }
    printf("audio 1s peak=%.3f rms=%.3f\n", peak, sqrtf(rms / 24000));
    return nan ? 1 : 0;
}
#endif

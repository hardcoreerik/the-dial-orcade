// RINGWARDEN — circular arena shooter for Guition JC3636F118C (ESP32-S31 knob)
// Tempest-meets-Geometry-Wars on the round 360x360 display. Ship rides the
// outer ring, KNOB rotation moves it 1:1 around the ring (~30 detents/rev =
// one full revolution), enemies spiral out from the core, TOUCH left=FIRE,
// right=DASH/PHASE, center-hold=NOVA. 60fps budget: full redraw into PSRAM
// double buffer, QSPI 80MHz DMA overlapped (8ms measured on ElfOffRoad),
// pre-rendered nebula background memcpy + capped entities (enemies<=64,
// bullets<=128, particles<=512). Additive glow + analytic-AA vector shapes.
// Audio: code synth -> PCM5100A 3.5mm jack (I2S1 48k APLL, XSMT GPIO50) +
// buzzer GPIO44 SFX. No speaker on F118. BT A2DP: future port (ElfOffRoad
// gets it first). Host build: -DRINGWARDEN_HOST renders preview PPMs.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef RINGWARDEN_HOST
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
    if (r > 255) r = 255; if (g > 255) g = 255; if (b > 255) b = 255;
    if (r < 0) r = 0; if (g < 0) g = 0; if (b < 0) b = 0;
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
    if (x0 < 0) x0 = 0; if (x1 >= W) x1 = W - 1;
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
// AA ring: analytic radial falloff, additive glow
static void ring_glow(float cx, float cy, float r, float width, int cr, int cg, int cb, float gain) {
    int ext = (int)(r + width + 2);
    int x0 = (int)cx - ext, x1 = (int)cx + ext, y0 = (int)cy - ext, y1 = (int)cy + ext;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0; if (x1 >= W) x1 = W - 1; if (y1 >= H) y1 = H - 1;
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
            float dx = x - cx, dy = y - cy;
            float d = sqrtf(dx * dx + dy * dy);
            float a = 1.0f - fabsf(d - r) / width;
            if (a <= 0) continue;
            a = a * a * gain;
            add_px(x, y, (int)(cr * a), (int)(cg * a), (int)(cb * a));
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
    if (y0 < 0) y0 = 0; if (y1 >= H) y1 = H - 1;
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
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            float dx = (x - CX) / 180.0f, dy = (y - CY) / 180.0f;
            float d = sqrtf(dx * dx + dy * dy);
            float n = vnoise(x * 0.012f, y * 0.012f) * 0.55f
                    + vnoise(x * 0.035f + 7, y * 0.035f) * 0.30f
                    + vnoise(x * 0.09f, y * 0.09f + 3) * 0.15f;
            float n2 = vnoise(x * 0.02f + 31, y * 0.02f + 17);
            float vig = clampf(1.15f - d * d * 0.85f, 0.05f, 1.0f);
            int r = (int)((6 + n * 34 + n2 * 10) * vig);
            int g = (int)((4 + n * 14 + n2 * 26) * vig);
            int b = (int)((16 + n * 62 + n2 * 30) * vig);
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
#ifndef RINGWARDEN_HOST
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
enum { ST_TITLE, ST_COUNT, ST_PLAY, ST_OVER, ST_INITIALS };
enum { EN_CHASER, EN_WEAVER, EN_DART, EN_TANK, EN_SPLIT };
enum { PU_SPREAD, PU_RAPID, PU_SHIELD, PU_NOVA, PU_REPAIR };
#define MAX_EN 64
#define MAX_BUL 128
#define MAX_EBUL 64
#define MAX_PART 512
#define MAX_PU 8
typedef struct { int alive, type, hp; float ang, rad, spd, spin, wob, flash; } enemy_t;
typedef struct { int alive; float x, y, vx, vy, life; } bullet_t;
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
static float health = 100, shield_t, spread_t, rapid_t, dash_cd, dash_t, invuln_t;
static float nova_charge = 0.35f, nova_hold_t, nova_wave_r = -1;
static float fire_cd, shake_t, flash_t, banner_t;
static char banner[32];
static int score, hi_score, wave, combo, combo_best;
static float combo_t;
static int spawn_left, spawn_total;
static float spawn_timer;
static int boss_active, boss_hp, boss_hp_max;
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
    snprintf(banner, sizeof(banner), "%s", txt); banner_t = 1.8f;
}
static void enemy_color(int type, int *r, int *g, int *b) {
    switch (type) {
        case EN_WEAVER: *r = 255; *g = 60; *b = 220; break;
        case EN_DART:   *r = 255; *g = 150; *b = 40; break;
        case EN_TANK:   *r = 255; *g = 50; *b = 50; break;
        case EN_SPLIT:  *r = 120; *g = 255; *b = 90; break;
        default:        *r = 60; *g = 220; *b = 255; break;
    }
}
static float enemy_radius(int type) {
    return type == EN_TANK ? 17 : type == EN_DART ? 8 : type == EN_SPLIT ? 13 : 11;
}
static void spawn_enemy(int type, float ang, float rad) {
    for (int i = 0; i < MAX_EN; i++) if (!enemies[i].alive) {
        enemy_t *e = &enemies[i];
        e->alive = 1; e->type = type; e->ang = ang; e->rad = rad;
        e->spin = rndf() * TAU_F; e->wob = rndf() * TAU_F; e->flash = 0;
        float ws = 1.0f + wave * 0.045f;
        switch (type) {
            case EN_WEAVER: e->hp = 2; e->spd = 26 * ws; break;
            case EN_DART:   e->hp = 1; e->spd = 58 * ws; break;
            case EN_TANK:   e->hp = 9 + wave / 2; e->spd = 13 * ws; break;
            case EN_SPLIT:  e->hp = 3; e->spd = 22 * ws; break;
            default:        e->hp = 1 + (wave > 6); e->spd = 32 * ws; break;
        }
        int r, g, b; enemy_color(type, &r, &g, &b);
        explode(CX + rad * cosf(ang), CY + rad * sinf(ang), 5, r, g, b, 40);
        return;
    }
}
static int pick_enemy_type(void) {
    float u = rndf();
    if (wave >= 4 && u < 0.10f) return EN_TANK;
    if (wave >= 3 && u < 0.26f) return EN_DART;
    if (wave >= 2 && u < 0.48f) return EN_WEAVER;
    if (wave >= 5 && u < 0.60f) return EN_SPLIT;
    return EN_CHASER;
}
static void start_wave(int w) {
    wave = w;
    boss_active = (w % 5 == 0);
    if (boss_active) {
        boss_hp_max = boss_hp = 55 + w * 9;
        boss_ang = 0; boss_fire_t = 1.2f; boss_spawn_t = 2.0f; boss_flash = 0;
        spawn_left = 0;
        show_banner("CORE AWAKENS");
        ev_beep += 2;
        static const int bf[] = {392, 392, 587}, bm[] = {120, 120, 260};
        buzz_seq(bf, bm, 3);
    } else {
        spawn_total = spawn_left = 7 + w * 4;
        spawn_timer = 0.4f;
        char buf[32]; snprintf(buf, sizeof(buf), "WAVE %d", w);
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
    nova_charge = 0.35f; nova_wave_r = -1; invuln_t = 1.0f;
    ship_ang = ship_target = -PI_F / 2; ship_vel = 0;
    boss_active = 0;
}
static void drop_powerup(float ang, float rad) {
    if (rndf() > 0.16f) return;
    for (int i = 0; i < MAX_PU; i++) if (!powerups[i].alive) {
        powerups[i].alive = 1;
        powerups[i].type = (int)(rndf() * 5) % 5;
        powerups[i].ang = ang; powerups[i].rad = rad;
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
        int base = e->type == EN_TANK ? 250 : e->type == EN_DART ? 150 : 100;
        int pts = base * mult;
        score += pts;
        char buf[16]; snprintf(buf, sizeof(buf), "+%d", pts);
        float_text(x, y - 14, buf, 255, 240, 160);
        nova_charge = clampf(nova_charge + 0.022f, 0, 1);
        drop_powerup(e->ang, e->rad);
    }
    if (e->type == EN_SPLIT && !by_nova) {
        spawn_enemy(EN_DART, e->ang - 0.16f, e->rad);
        spawn_enemy(EN_DART, e->ang + 0.16f, e->rad);
    }
    ev_boom++;
    buzz(180, 45);
}
static void damage_player(float amt, const char *why) {
    if (attract || invuln_t > 0 || dash_t > 0) return;
    if (shield_t > 0) {
        shield_t = 0; invuln_t = 0.8f;
        show_banner("SHIELD DOWN");
        ev_hit++; buzz(660, 90);
        printf("SHIELD BLOCK %s\n", why);
        return;
    }
    health -= amt;
    combo = 0; combo_t = 0;
    flash_t = 0.35f; shake_t = 0.45f; invuln_t = 0.7f;
    ev_hit++;
    static const int hf[] = {220, 147}, hm[] = {90, 160};
    buzz_seq(hf, hm, 2);
    printf("HIT %s dmg=%.0f health=%.0f\n", why, amt, health);
    if (health <= 0) {
        health = 0;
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
static void fire_bullets(void) {
    int n = spread_t > 0 ? 3 : 1;
    float sx = CX + (RING_R - 14) * cosf(ship_ang);
    float sy = CY + (RING_R - 14) * sinf(ship_ang);
    for (int k = 0; k < n; k++) {
        float a = ship_ang + PI_F + (k - (n - 1) / 2.0f) * 0.085f;
        for (int i = 0; i < MAX_BUL; i++) if (!bullets[i].alive) {
            bullets[i].alive = 1;
            bullets[i].x = sx; bullets[i].y = sy;
            bullets[i].vx = cosf(a) * 540; bullets[i].vy = sinf(a) * 540;
            bullets[i].life = 0.85f;
            break;
        }
    }
    spawn_part(sx, sy, -cosf(ship_ang) * 30, -sinf(ship_ang) * 30, 0.12f, 3.2f, 180, 240, 255);
    ev_zap++;
    buzz(1568, 22);
}
static void do_nova(void) {
    if (nova_charge < 1.0f || attract) return;
    nova_charge = 0; nova_wave_r = 6;
    for (int i = 0; i < MAX_EN; i++)
        if (enemies[i].alive) kill_enemy(&enemies[i], 1);
    memset(ebullets, 0, sizeof(ebullets));
    if (boss_active) { boss_hp -= 18; boss_flash = 0.3f; }
    shake_t = 0.5f; flash_t = 0.25f;
    ev_nova++;
    static const int nf[] = {262, 523, 1047, 2093}, nm[] = {70, 70, 90, 200};
    buzz_seq(nf, nm, 4);
    show_banner("NOVA");
    printf("NOVA fired score=%d\n", score);
}
static void apply_powerup(int type, float x, float y) {
    const char *name = "";
    switch (type) {
        case PU_SPREAD: spread_t = 12; name = "SPREAD"; break;
        case PU_RAPID: rapid_t = 12; name = "RAPID"; break;
        case PU_SHIELD: shield_t = 20; name = "SHIELD"; break;
        case PU_NOVA: nova_charge = 1.0f; name = "NOVA READY"; break;
        default: health = clampf(health + 25, 0, 100); name = "REPAIR +25"; break;
    }
    show_banner(name);
    float_text(x, y - 16, name, 140, 255, 190);
    ev_power++;
    static const int pf[] = {880, 1175, 1568}, pm[] = {60, 60, 120};
    buzz_seq(pf, pm, 3);
    printf("POWERUP %s\n", name);
}

// ---------- update ----------
static int in_fire, in_dash, in_nova_touch;
static void game_update(float dt) {
    game_t += dt;
    if (banner_t > 0) banner_t -= dt;
    if (shake_t > 0) shake_t -= dt;
    if (flash_t > 0) flash_t -= dt;
    if (combo_t > 0) { combo_t -= dt; if (combo_t <= 0) combo = 0; }
    if (shield_t > 0) shield_t -= dt;
    if (spread_t > 0) spread_t -= dt;
    if (rapid_t > 0) rapid_t -= dt;
    if (dash_cd > 0) dash_cd -= dt;
    if (dash_t > 0) dash_t -= dt;
    if (invuln_t > 0) invuln_t -= dt;
    if (boss_flash > 0) boss_flash -= dt;
    if (nova_wave_r >= 0) { nova_wave_r += dt * 420; if (nova_wave_r > 240) nova_wave_r = -1; }

    // ship spring toward knob target (smooth between detents)
    float diff = ang_diff(ship_target, ship_ang);
    ship_vel += (diff * 90.0f - ship_vel * 14.0f) * dt;
    ship_ang = ang_wrap(ship_ang + ship_vel * dt);
    int lane = (int)floorf((ship_ang + PI_F) / (TAU_F / 24.0f));
    if (lane != lane_idx) { lane_idx = lane; /* haptic tick in platform layer via flag */ }
    // engine trail
    float sx = CX + RING_R * cosf(ship_ang), sy = CY + RING_R * sinf(ship_ang);
    if (state == ST_PLAY || state == ST_TITLE) {
        float ta = ship_ang - ship_vel * 0.02f;
        spawn_part(CX + (RING_R + 9) * cosf(ta), CY + (RING_R + 9) * sinf(ta),
                   cosf(ship_ang) * 26 + (rndf() - 0.5f) * 22,
                   sinf(ship_ang) * 26 + (rndf() - 0.5f) * 22,
                   0.30f, dash_t > 0 ? 4.2f : 2.4f,
                   dash_t > 0 ? 255 : 70, dash_t > 0 ? 220 : 190, 255);
    }
    (void)sx; (void)sy;

    if (attract) { // AI demo: chase nearest enemy, auto-fire
        float best = 1e9f, ba = ship_target;
        for (int i = 0; i < MAX_EN; i++) if (enemies[i].alive) {
            float d = fabsf(ang_diff(enemies[i].ang, ship_ang)) - enemies[i].rad * 0.002f;
            if (d < best) { best = d; ba = enemies[i].ang; }
        }
        ship_target = ba;
        in_fire = count_enemies() > 0;
        if (count_enemies() == 0 && spawn_left == 0) start_wave(1 + (int)(game_t / 25) % 4);
    }

    // spawning
    if ((state == ST_PLAY || attract) && spawn_left > 0) {
        spawn_timer -= dt;
        if (spawn_timer <= 0) {
            spawn_timer = clampf(1.05f - wave * 0.07f, 0.34f, 1.05f);
            int batch = wave >= 6 && rndf() < 0.4f ? 2 : 1;
            for (int i = 0; i < batch && spawn_left > 0; i++, spawn_left--)
                spawn_enemy(pick_enemy_type(), rndf() * TAU_F, CORE_R + 6);
        }
    }
    // boss behavior
    if (boss_active && (state == ST_PLAY || attract)) {
        boss_ang += dt * (0.35f + wave * 0.02f);
        boss_fire_t -= dt;
        if (boss_fire_t <= 0) {
            boss_fire_t = clampf(1.7f - wave * 0.06f, 0.85f, 1.7f);
            int n = 5 + wave / 3; if (n > 10) n = 10;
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
        boss_spawn_t -= dt;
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
                score += 1000 * wave;
                nova_charge = 1.0f;
                health = clampf(health + 20, 0, 100);
                show_banner("CORE DOWN +20 HULL");
                printf("BOSS DOWN wave=%d score=%d\n", wave, score);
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

    // fire / dash / nova input
    if (state == ST_PLAY || attract) {
        fire_cd -= dt;
        if (in_fire && fire_cd <= 0) {
            fire_cd = rapid_t > 0 ? 0.085f : 0.16f;
            fire_bullets();
        }
        if (in_dash && dash_cd <= 0 && !attract) {
            dash_cd = 1.15f; dash_t = 0.38f; invuln_t = 0.45f;
            ship_target = ang_wrap(ship_target + last_dir * 0.85f);
            ev_dash++; buzz(1047, 60);
            printf("DASH dir=%d\n", last_dir);
        }
        if (in_nova_touch && !attract) {
            nova_hold_t += dt;
            if (nova_hold_t > 0.25f) { do_nova(); nova_hold_t = -1.0f; }
        } else nova_hold_t = 0;
    }

    // enemies
    for (int i = 0; i < MAX_EN; i++) {
        enemy_t *e = &enemies[i];
        if (!e->alive) continue;
        e->spin += dt * 2.4f; e->wob += dt * 3.1f;
        if (e->flash > 0) e->flash -= dt;
        float spiral = e->type == EN_WEAVER ? sinf(e->wob) * 0.55f : 0.18f;
        e->ang = ang_wrap(e->ang + spiral * dt * (e->type == EN_DART ? 0.4f : 1.0f));
        // mild homing toward ship lane late in flight
        if (e->rad > 95 && e->type != EN_TANK)
            e->ang = ang_wrap(e->ang + ang_diff(ship_ang, e->ang) * dt * 0.22f);
        e->rad += e->spd * dt;
        if (e->rad >= RING_R - 4) {
            float x = CX + e->rad * cosf(e->ang), y = CY + e->rad * sinf(e->ang);
            int r, g, b; enemy_color(e->type, &r, &g, &b);
            explode(x, y, 26, r, g, b, 150);
            e->alive = 0;
            float da = fabsf(ang_diff(e->ang, ship_ang));
            if (state == ST_PLAY && !attract) {
                if (da < 0.14f) damage_player(e->type == EN_TANK ? 22 : 15, "ram");
                else damage_player(7, "breach");
            }
            ev_boom++;
        }
    }
    // bullets
    for (int i = 0; i < MAX_BUL; i++) {
        bullet_t *bl = &bullets[i];
        if (!bl->alive) continue;
        bl->life -= dt;
        bl->x += bl->vx * dt; bl->y += bl->vy * dt;
        float dx = bl->x - CX, dy = bl->y - CY;
        float rad = sqrtf(dx * dx + dy * dy);
        if (bl->life <= 0 || rad < 8) { bl->alive = 0; continue; }
        // boss weak points: 4 nodes on rotating core rim
        if (boss_active && rad < 58) {
            float ba = atan2f(dy, dx);
            int hit_node = 0;
            for (int k = 0; k < 4; k++) {
                float na = boss_ang + k * PI_F / 2;
                if (fabsf(ang_diff(ba, na)) < 0.30f && rad > 30) hit_node = 1;
            }
            if (hit_node) {
                bl->alive = 0;
                if (!attract) boss_hp--;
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
            float ex = CX + e->rad * cosf(e->ang), ey = CY + e->rad * sinf(e->ang);
            float ddx = bl->x - ex, ddy = bl->y - ey;
            float rr = enemy_radius(e->type) + 4;
            if (ddx * ddx + ddy * ddy < rr * rr) {
                bl->alive = 0;
                e->hp--; e->flash = 0.12f;
                explode(bl->x, bl->y, 5, 255, 255, 220, 90);
                if (e->hp <= 0) kill_enemy(e, 0);
                break;
            }
        }
    }
    // enemy orbs
    for (int i = 0; i < MAX_EBUL; i++) {
        bullet_t *bl = &ebullets[i];
        if (!bl->alive) continue;
        bl->life -= dt;
        bl->x += bl->vx * dt; bl->y += bl->vy * dt;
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
        if (p->rad >= RING_R - 2) {
            p->alive = 0;
            if (state == ST_PLAY && !attract &&
                fabsf(ang_diff(p->ang, ship_ang)) < 0.17f) {
                apply_powerup(p->type, CX + RING_R * cosf(p->ang), CY + RING_R * sinf(p->ang));
            }
        }
    }
    // particles + floaters
    for (int i = 0; i < MAX_PART; i++) {
        part_t *p = &parts[i];
        if (!p->alive) continue;
        p->life -= dt;
        if (p->life <= 0) { p->alive = 0; continue; }
        float dr = expf(-p->drag * dt);
        p->vx *= dr; p->vy *= dr;
        p->x += p->vx * dt; p->y += p->vy * dt;
    }
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) {
        ftxt[i].life -= dt; ftxt[i].y -= dt * 26;
    }
    for (int i = 0; i < 90; i++) stars[i].ang += dt * 0.012f;
}

// ---------- render ----------
static void draw_ship(float t) {
    float sx = CX + RING_R * cosf(ship_ang), sy = CY + RING_R * sinf(ship_ang);
    float a = ship_ang + PI_F; // nose toward center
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
        poly_fill(xs, ys, 4, C(18, 60, 110));
        // shaded top facet
        float tx[3] = {xs[0], xs[1], sx}, ty[3] = {ys[0], ys[1], sy};
        poly_fill(tx, ty, 3, C(36, 120, 190));
        poly_glow(xs, ys, 4, 90, 220, 255, 0.95f);
        disc(sx + ca * 3, sy + sa * 3, 4.5f, C(200, 250, 255));
        disc(sx + ca * 4 - 1, sy + sa * 4 - 1, 1.8f, C(255, 255, 255));
    }
    if (shield_t > 0) ring_glow(sx, sy, 24 + sinf(t * 6) * 2, 4, 90, 255, 170, 0.55f);
    if (dash_t > 0) ring_glow(sx, sy, 20, 6, 255, 220, 120, 0.7f);
}
static void draw_enemy(enemy_t *e, float t) {
    float x = CX + e->rad * cosf(e->ang), y = CY + e->rad * sinf(e->ang);
    int r, g, b; enemy_color(e->type, &r, &g, &b);
    if (e->flash > 0) { r = 255; g = 255; b = 255; }
    float rad = enemy_radius(e->type);
    int sides = e->type == EN_TANK ? 6 : e->type == EN_WEAVER ? 5 : e->type == EN_DART ? 3 : 4;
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
        case PU_SHIELD: return "O"; case PU_NOVA: return "N";
        default: return "+";
    }
}
static void render_scene(float t) {
    memcpy(g_fb, bg_fb, W * H * 2);
    float shx = shake_t > 0 ? (rndf() * 2 - 1) * 9 * shake_t : 0;
    float shy = shake_t > 0 ? (rndf() * 2 - 1) * 9 * shake_t : 0;
    // twinkling parallax stars
    for (int i = 0; i < 90; i++) {
        float x = CX + stars[i].rad * cosf(stars[i].ang) + shx * 0.4f;
        float y = CY + stars[i].rad * sinf(stars[i].ang) + shy * 0.4f;
        int br = 60 + (int)(70 * (0.5f + 0.5f * sinf(t * 2.4f + stars[i].tw)));
        add_px((int)x, (int)y, br, br, br + 30);
    }
    // arena rings + lane ticks
    ring_glow(CX + shx, CY + shy, RING_R, 3.5f, 70, 190, 255, 0.85f);
    ring_glow(CX + shx, CY + shy, RING_R + 9, 2.5f, 50, 110, 220, 0.4f);
    ring_glow(CX + shx, CY + shy, RING_R - 34, 2.0f, 60, 90, 200, 0.22f);
    ring_glow(CX + shx, CY + shy, 86, 2.0f, 90, 70, 190, 0.18f);
    for (int k = 0; k < 24; k++) {
        float a = k * TAU_F / 24;
        float r0 = RING_R - 7, r1 = RING_R + 7;
        glow_line(CX + shx + r0 * cosf(a), CY + shy + r0 * sinf(a),
                  CX + shx + r1 * cosf(a), CY + shy + r1 * sinf(a), 80, 160, 255, 0.35f);
    }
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
        glow_line(bl->x - bl->vx * 0.028f, bl->y - bl->vy * 0.028f, bl->x, bl->y,
                  140, 235, 255, 1.0f);
        add_px((int)bl->x, (int)bl->y, 255, 255, 255);
    }
    for (int i = 0; i < MAX_EBUL; i++) if (ebullets[i].alive) {
        bullet_t *bl = &ebullets[i];
        ring_glow(bl->x, bl->y, 5, 4, 255, 90, 60, 0.95f);
        disc(bl->x, bl->y, 3, C(255, 210, 170));
    }
    // particles additive
    for (int i = 0; i < MAX_PART; i++) {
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
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++)
            blend_px(i, j, 8, 14, 34, 205);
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
    arc_glow(CX, CY, 170, -PI_F * 0.28f, -PI_F * 0.28f + PI_F * 0.56f * nova_charge,
             nova_charge >= 1 ? 255 : 150, nova_charge >= 1 ? 230 : 120, 255,
             nova_charge >= 1 ? 0.7f + 0.3f * sinf(t * 8) : 0.8f);
    draw_text_c(66, 282, "HULL", 1, 120, 255, 180);
    draw_text_c(294, 282, nova_charge >= 1 ? "NOVA!" : "NOVA", 1, 200, 180, 255);
    snprintf(buf, sizeof(buf), "%d", score);
    draw_text_c(180, 16, buf, 3, 235, 250, 255);
    snprintf(buf, sizeof(buf), "WAVE %d", wave);
    draw_text_c(180, 42, buf, 2, 150, 200, 255);
    if (combo >= 4) {
        int mult = 1 + combo / 8; if (mult > 8) mult = 8;
        snprintf(buf, sizeof(buf), "%d COMBO x%d", combo, mult);
        draw_text_c(180, 62, buf, 2, 255, 214, 90);
        rect(130, 80, (int)(100 * clampf(combo_t / 3.0f, 0, 1)), 4, C(255, 190, 70));
    }
    if (spread_t > 0 || rapid_t > 0 || shield_t > 0) {
        snprintf(buf, sizeof(buf), "%s%s%s", spread_t > 0 ? "SPREAD " : "",
                 rapid_t > 0 ? "RAPID " : "", shield_t > 0 ? "SHIELD" : "");
        draw_text_c(180, 318, buf, 2, 140, 255, 190);
    }
    // touch zone hints
    draw_text_c(52, 196, "FIRE", 2, in_fire ? 255 : 90, in_fire ? 240 : 140, 255);
    draw_text_c(308, 196, "DASH", 2, in_dash ? 255 : 90, in_dash ? 220 : 140, 160);
    if (dash_cd > 0) rect(283, 216, (int)(50 * (1 - dash_cd / 1.15f)), 4, C(255, 200, 110));
    if (banner_t > 0) {
        float f = clampf(banner_t, 0, 1);
        draw_text_c(180, 96, banner, 3, (int)(255 * f), (int)(236 * f), (int)(170 * f));
    }
}
static void draw_settings(void) {
    panel(55, 62, 250, 236);
    draw_text_c(180, 76, "SETTINGS", 3, 235, 250, 255);
    char buf[40];
    snprintf(buf, sizeof(buf), "VOLUME %d%%", aud_vol_pct);
    draw_text_c(180, 116, buf, 2, 200, 230, 255);
    rect(95, 140, 170, 8, C(40, 60, 100));
    rect(95, 140, 170 * aud_vol_pct / 100, 8, C(90, 220, 255));
    draw_text_c(78, 132, "-", 3, 255, 255, 255);
    draw_text_c(282, 132, "+", 3, 255, 255, 255);
    snprintf(buf, sizeof(buf), "AUDIO %s", aud_mode == 0 ? "MUSIC+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
    draw_text_c(180, 162, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "BUZZER %s", buzzer_on ? "ON" : "OFF");
    draw_text_c(180, 192, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "BRIGHT %d%%", bright_pct);
    draw_text_c(180, 222, buf, 2, 200, 230, 255);
    draw_text_c(78, 214, "-", 3, 255, 255, 255);
    draw_text_c(282, 214, "+", 3, 255, 255, 255);
    draw_text_c(180, 256, "CLOSE", 3, 255, 224, 120);
    draw_text_c(180, 284, "KNOB = VOLUME", 1, 140, 180, 220);
}
static void render_ui(float t) {
    if (state == ST_TITLE) {
        // logo with glow layers
        draw_text_c(180, 58, "RINGWARDEN", 5, 40, 90, 160);
        draw_text_c(180, 56, "RINGWARDEN", 5, 150, 235, 255);
        draw_text_c(180, 100, "KNOB STEERS THE RING", 2, 190, 220, 255);
        panel(48, 238, 264, 96);
        draw_text_c(180, 248, "TURN KNOB - MOVE", 2, 220, 240, 255);
        draw_text_c(180, 268, "LEFT TOUCH - FIRE", 2, 160, 230, 255);
        draw_text_c(180, 288, "RIGHT TOUCH - DASH", 2, 255, 214, 150);
        draw_text_c(180, 308, "HOLD CENTER - NOVA", 2, 210, 180, 255);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 196, "TOUCH TO START", 3, 255, 240, 170);
        char buf[40];
        snprintf(buf, sizeof(buf), "HI %d %s", hi_score, initials);
        draw_text_c(180, 222, buf, 2, 255, 214, 90);
    } else if (state == ST_COUNT) {
        draw_hud(t);
        char buf[8];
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
        snprintf(buf, sizeof(buf), "WAVE %d  COMBO %d", wave, combo_best);
        draw_text_c(180, 184, buf, 2, 170, 210, 255);
        if (state == ST_INITIALS) {
            draw_text_c(180, 210, "NEW HI! KNOB + TOUCH", 2, 255, 224, 120);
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

// ---------- input / state transitions (shared host+device) ----------
#ifndef RINGWARDEN_HOST
static void save_settings(void);
static void save_hi(void);
static void haptic(uint8_t effect, int min_gap_ms);
static void set_brightness(int pct);
#else
static void save_settings(void) {}
static void save_hi(void) {}
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
#endif
static void start_game(void) {
    attract = 0;
    reset_run();
    state = ST_COUNT; state_t = 0; count_t = 3.0f; count_last = 4;
    aud_intensity = 1;
    printf("START countdown\n");
}
static int prev_lane_for_haptic;
static void handle_input(int detents, int touching, int tx, int ty, int touch_edge, float dt, float t) {
    // gear tap toggles settings (pause)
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
            if (ty > 108 && ty < 156) {
                if (tx < 110) aud_vol_pct = aud_vol_pct > 10 ? aud_vol_pct - 10 : 0;
                else if (tx > 250) aud_vol_pct = aud_vol_pct < 90 ? aud_vol_pct + 10 : 100;
                ev_tick++; buzz(1568, 35);
            } else if (ty >= 156 && ty < 186) {
                aud_mode = (aud_mode + 1) % 3;
                snprintf(osd_text, sizeof(osd_text), "AUDIO %s",
                         aud_mode == 0 ? "MUSIC+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
                osd_until = t + 1.6f; ev_tick++; buzz(1175, 45);
            } else if (ty >= 186 && ty < 214) {
                buzzer_on = !buzzer_on;
                ev_tick++; buzz(1319, 60);
            } else if (ty >= 214 && ty < 244) {
                if (tx < 110) bright_pct = bright_pct > 30 ? bright_pct - 10 : 20;
                else if (tx > 250) bright_pct = bright_pct < 90 ? bright_pct + 10 : 100;
                set_brightness(bright_pct);
                ev_tick++; buzz(1568, 35);
            } else if (ty >= 244) {
                settings_open = 0; save_settings(); ev_tick++; buzz(1319, 40);
            }
        }
        in_fire = in_dash = in_nova_touch = 0;
        return;
    }
    switch (state) {
        case ST_TITLE:
            if (touch_edge || detents) start_game();
            break;
        case ST_COUNT:
            if (detents) {
                ship_target = ang_wrap(ship_target + detents * (TAU_F / 30.0f));
                last_dir = detents > 0 ? 1 : -1;
            }
            break;
        case ST_PLAY: {
            if (detents) {
                ship_target = ang_wrap(ship_target + detents * (TAU_F / 30.0f));
                last_dir = detents > 0 ? 1 : -1;
            }
            if (lane_idx != prev_lane_for_haptic) {
                prev_lane_for_haptic = lane_idx;
                haptic(24, 90); // lane-crossing tick
            }
            in_fire = touching && tx < 148;
            in_dash = touching && tx > 212;
            in_nova_touch = touching && tx >= 148 && tx <= 212 && ty > 120 && ty < 240;
            break;
        }
        case ST_OVER:
            in_fire = in_dash = in_nova_touch = 0;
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
                char c = initials[init_pos] + (detents > 0 ? 1 : -1);
                if (c > 'Z') c = 'A'; if (c < 'A') c = 'Z';
                initials[init_pos] = c;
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
            start_wave(1);
            printf("GO\n");
        }
    }
}

#ifndef RINGWARDEN_HOST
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
static i2c_master_dev_handle_t touch_dev, hap_dev;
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
    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .scl_speed_hz = 400000};
    dc.device_address = 0x15;
    if (i2c_master_probe(bus, 0x15, 20) == ESP_OK) i2c_master_bus_add_device(bus, &dc, &touch_dev);
    dc.device_address = 0x5A;
    if (i2c_master_probe(bus, 0x5A, 20) == ESP_OK) i2c_master_bus_add_device(bus, &dc, &hap_dev);
    printf("I2C touch=%p haptics=%p\n", touch_dev, hap_dev);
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
static bool touch_read(int *tx, int *ty) {
    if (!touch_dev || gpio_get_level(TOUCH_INT) != 0) return false;
    uint8_t t[6] = {0};
    if (!i2c_rd(touch_dev, 0x01, t, 6)) return false;
    if (t[1] == 0 || t[1] > 2) return false;
    *tx = ((t[2] & 0x0F) << 8) | t[3];
    *ty = ((t[4] & 0x0F) << 8) | t[5];
    return true;
}
// encoder pair-order decode (ElfOffRoad proven; ENC_DIR_SIGN -1: A-first=LEFT)
#define ENC_DIR_SIGN (-1)
#define ENC_RING 128
typedef struct { uint32_t t_ms; uint8_t pin, la, lb; } edge_t;
static volatile edge_t edge_ring[ENC_RING];
static volatile uint32_t edge_head;
static uint32_t edge_tail;
static volatile int32_t detent_queue;
static int32_t detent_total;
static int pending_pin;
static uint32_t pending_ms, last_fall_ms[2], suppress_until_ms;
static int suppress_pin;
static void IRAM_ATTR enc_isr(void *arg) {
    int pin = (int)(intptr_t)arg;
    uint32_t h = edge_head;
    edge_ring[h & (ENC_RING - 1)].t_ms = (uint32_t)(xTaskGetTickCountFromISR() * portTICK_PERIOD_MS);
    edge_ring[h & (ENC_RING - 1)].pin = (uint8_t)pin;
    edge_ring[h & (ENC_RING - 1)].la = gpio_get_level(ENC_A);
    edge_ring[h & (ENC_RING - 1)].lb = gpio_get_level(ENC_B);
    edge_head = h + 1;
}
static void emit_detent(int dir) {
    dir *= ENC_DIR_SIGN;
    detent_queue += dir;
    detent_total += dir;
}
static int encoder_poll(uint32_t now_ms) {
    while (edge_tail != edge_head) {
        edge_t e = edge_ring[edge_tail & (ENC_RING - 1)];
        edge_tail++;
        int level = (e.pin == ENC_A) ? e.la : e.lb;
        if (level != 0) continue;
        int idx = (e.pin == ENC_A) ? 0 : 1;
        if (e.t_ms - last_fall_ms[idx] < 10) continue;
        last_fall_ms[idx] = e.t_ms;
        if (pending_pin == 0 && e.pin == suppress_pin &&
            (int32_t)(e.t_ms - suppress_until_ms) < 0) continue;
        if (pending_pin == 0) {
            pending_pin = e.pin; pending_ms = e.t_ms;
        } else if (pending_pin == e.pin) {
            emit_detent(e.pin == ENC_A ? +1 : -1);
            pending_ms = e.t_ms;
        } else if (e.t_ms - pending_ms <= 45) {
            emit_detent(pending_pin == ENC_A ? +1 : -1);
            suppress_pin = e.pin; suppress_until_ms = e.t_ms + 50;
            pending_pin = 0;
        } else {
            emit_detent(pending_pin == ENC_A ? +1 : -1);
            pending_pin = e.pin; pending_ms = e.t_ms;
        }
    }
    if (pending_pin && now_ms - pending_ms > 45) {
        emit_detent(pending_pin == ENC_A ? +1 : -1);
        pending_pin = 0;
    }
    int d = detent_queue;
    detent_queue = 0;
    return d;
}
static void encoder_init(void) {
    gpio_config_t enc = {.pin_bit_mask = (1ULL << ENC_A) | (1ULL << ENC_B),
                         .mode = GPIO_MODE_INPUT, .pull_up_en = 1, .intr_type = GPIO_INTR_ANYEDGE};
    gpio_config(&enc);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(ENC_A, enc_isr, (void *)(intptr_t)ENC_A);
    gpio_isr_handler_add(ENC_B, enc_isr, (void *)(intptr_t)ENC_B);
}
// NVS
static void load_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("ringfall", NVS_READONLY, &h) != ESP_OK) return;
    int32_t v;
    if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_score = v;
    size_t len = sizeof(initials);
    nvs_get_str(h, "ini", initials, &len);
    if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
    if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
    if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
    if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
    nvs_close(h);
    printf("NVS hi=%d ini=%s vol=%d mode=%d buzz=%d bright=%d\n",
           hi_score, initials, aud_vol_pct, aud_mode, buzzer_on, bright_pct);
}
static void save_settings(void) {
    nvs_handle_t h;
    if (nvs_open("ringfall", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "vol", aud_vol_pct);
    nvs_set_i32(h, "mode", aud_mode);
    nvs_set_i32(h, "buzz", buzzer_on);
    nvs_set_i32(h, "bright", bright_pct);
    nvs_commit(h); nvs_close(h);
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
    encoder_init();
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);
    attract = 1;
    reset_run();
    start_wave(1);
    aud_intensity = 0;
    state = ST_TITLE;
    printf("TITLE attract hi=%d\n", hi_score);

    int cur = 0;
    int64_t stat_us = esp_timer_get_time();
    int frames = 0; double frame_ms_sum = 0, frame_ms_max = 0;
    float t = 0;
    int was_touching = 0;
    while (1) {
        int64_t frame_start = esp_timer_get_time();
        float dt = 1.0f / 60.0f;
        t += dt;
        uint32_t now_ms = (uint32_t)(frame_start / 1000);
        int detents = encoder_poll(now_ms);
        int tx = -1, ty = -1;
        int touching = touch_read(&tx, &ty) ? 1 : 0;
        int touch_edge = touching && !was_touching;
        was_touching = touching;
        handle_input(detents, touching, tx, ty, touch_edge, dt, t);
        buzzer_update(17);
        if (!settings_open) {
            state_update(dt);
            game_update(dt * timescale);
        }
        g_fb = fb[cur];
        render_scene(t);
        render_ui(t);
        xSemaphoreTake(trans_done, portMAX_DELAY);
        lcd_push_async(fb[cur]);
        cur ^= 1;
        int64_t elapsed = esp_timer_get_time() - frame_start;
        double ms = elapsed / 1000.0;
        frame_ms_sum += ms;
        if (ms > frame_ms_max) frame_ms_max = ms;
        frames++;
        if (frame_start - stat_us >= 1000000) {
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f state=%d wave=%d score=%d health=%.0f enemies=%d bullets=%d parts=%d combo=%d nova=%.2f detents=%ld audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max, state, wave, score,
                   health, count_enemies(), count_bullets(), count_parts(), combo,
                   nova_charge, (long)detent_total, aud_ok, aud_underruns,
                   aud_peak_milli / 1000.0f, aud_wr_fail,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            aud_peak_milli = 0;
            frames = 0; frame_ms_sum = 0; frame_ms_max = 0;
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
        // round mask like the physical display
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
    nova_charge = 0.72f; combo = 11; combo_t = 2.5f; score = 18400; spread_t = 8;
    for (int i = 0; i < 420; i++) {
        t += dt;
        ship_target = ang_wrap(ship_target + sinf(t * 1.7f) * 0.045f);
        in_fire = 1; in_dash = 0; in_nova_touch = 0;
        state_update(dt); game_update(dt);
        if (health < 55) health = 82; // keep demo alive for screenshot
    }
    for (int i = 0; i < 14; i++) spawn_enemy(i % 5, i * TAU_F / 14 + 0.4f, 62 + (i % 4) * 22);
    for (int i = 0; i < 26; i++) { t += dt; state_update(dt); game_update(dt); }
    flash_t = 0; shake_t = 0; render_scene(t); render_ui(t);
    write_ppm("ringwarden-gameplay.ppm");
    printf("gameplay enemies=%d bullets=%d parts=%d score=%d health=%.0f\n",
           count_enemies(), count_bullets(), count_parts(), score, health);
    // boss wave 5, 6s
    reset_run(); state = ST_PLAY; start_wave(5); aud_intensity = 2;
    nova_charge = 1.0f; score = 36100; combo = 17; combo_t = 2.8f;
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

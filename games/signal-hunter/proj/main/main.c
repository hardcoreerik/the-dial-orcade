// SIGNAL HUNTER — pocket SDR receiver game for Guition JC3636F118C knob.
// KNOB tunes, TOUCH picks mode/bandwidth, hunt hidden transmitters in a live
// spectrum+waterfall (turbo colormap, OrcSDR style), decode intel cards.
// REAL RF: Erik's esp-rtl-sdr v0.99.0 driver (AGPL-3.0, components/esp_rtl_sdr)
// + RTL-SDR dongle on USB host -> FFT spectrum/waterfall + real demod audio.
// No dongle = SIM mode, fully playable. RX only, no IQ recording/upload.
// Host build: -DSIGNAL_HOST renders preview PPMs + FFT self-test.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef SIGNAL_HOST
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
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_err.h"
#include "esp_rtl_sdr.h"
#include "knob_controls.h"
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
// AA ring: analytic radial falloff, additive glow
static void ring_glow(float cx, float cy, float r, float width, int cr, int cg, int cb, float gain) {
    // annular stamps: O(circumference), no bbox sqrt scan (perf fix)
    int steps=(int)(r*6.3f)+8; if(steps<16)steps=16;
    for(int i=0;i<steps;i++){float a=TAU_F*i/steps,ca=cosf(a),sa=sinf(a);
      for(int k=-1;k<=1;k++){float rr=r+k*width*0.45f;float g=gain*(k?0.35f:1.0f);
        add_px((int)(cx+rr*ca),(int)(cy+rr*sa),(int)(cr*g),(int)(cg*g),(int)(cb*g));}}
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
static void bg_prerender(void) {
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
        float dx = (x - CX) / 180.0f, dy = (y - CY) / 180.0f;
        float d = sqrtf(dx * dx + dy * dy);
        float n = vnoise(x * 0.015f, y * 0.015f) * 0.6f + vnoise(x * 0.05f + 9, y * 0.05f) * 0.4f;
        float vig = clampf(1.12f - d * d * 0.8f, 0.05f, 1.0f);
        int r = (int)((3 + n * 10) * vig), g = (int)((8 + n * 22) * vig), b = (int)((18 + n * 44) * vig);
        if ((x % 30 == 0) && (y % 30 == 0)) { r += 14; g += 30; b += 34; }
        bg_fb[y * W + x] = C(r, g, b);
    }
}
static uint16_t turbo_lut[256]; static uint8_t xbin_lut[292];
static void turbo_init(void) { for(int x=0;x<292;x++) xbin_lut[x]=x*256/292;
    static const float st[6][4] = {{0,0,0,20},{0.2f,0,0,100},{0.5f,0,180,255},
                                   {0.75f,255,255,0},{0.9f,255,0,0},{1,255,255,255}};
    for (int i = 0; i < 256; i++) {
        float t = i / 255.0f; int k = 0;
        while (k < 4 && t > st[k + 1][0]) k++;
        float f = (t - st[k][0]) / (st[k + 1][0] - st[k][0]);
        turbo_lut[i] = C((int)lerpf(st[k][1], st[k+1][1], f),
                         (int)lerpf(st[k][2], st[k+1][2], f),
                         (int)lerpf(st[k][3], st[k+1][3], f));
    }
}
static void panel(int x, int y, int w, int h) {
    rect(x,y,w,h,C(6,16,36)); // solid fill, no per-pixel blend (perf)
    glow_line(x, y, x + w, y, 60, 220, 255, 0.7f);
    glow_line(x, y + h, x + w, y + h, 60, 220, 255, 0.7f);
    glow_line(x, y, x, y + h, 60, 220, 255, 0.7f);
    glow_line(x + w, y, x + w, y + h, 60, 220, 255, 0.7f);
}
static void draw_gear(int cx, int cy) {
    for (int k = 0; k < 8; k++) {
        float a = k * TAU_F / 8;
        glow_line(cx + 7 * cosf(a), cy + 7 * sinf(a), cx + 12 * cosf(a), cy + 12 * sinf(a), 170, 220, 240, 0.8f);
    }
    ring_glow(cx, cy, 7, 3, 170, 220, 240, 0.9f);
    disc(cx, cy, 2.5f, C(220, 245, 255));
}
#define AUD_SR 24000.0f
static volatile int aud_mode;
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 1;
static volatile int aud_underruns, aud_peak_milli, aud_wr_fail;
static inline float soft_clip(float x) { return x / (1.0f + fabsf(x)); }
static uint32_t aud_rng = 0x1234567u;
static inline float aud_noise(void) {
    aud_rng ^= aud_rng << 13; aud_rng ^= aud_rng >> 17; aud_rng ^= aud_rng << 5;
    return ((aud_rng >> 8) & 0xFFFF) / 32768.0f - 1.0f;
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
#ifndef SIGNAL_HOST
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


// ---------- SIGNAL HUNTER core ----------
enum { ST_TITLE, ST_HOWTO, ST_PLAY, ST_CARD, ST_BANDCLEAR, ST_OVER, ST_LOG };
enum { MODE_WFM, MODE_NFM, MODE_AM, MODE_SSB, MODE_CW, MODE_COUNT };
static const char *mode_names[MODE_COUNT] = {"WFM", "NFM", "AM", "SSB", "CW"};
static const uint32_t mode_step[MODE_COUNT] = {50000, 6250, 1000, 100, 50};
static const uint32_t mode_bw_def[MODE_COUNT] = {180000, 12500, 6000, 2700, 500};
enum { SIG_FM, SIG_VOICE, SIG_AM, SIG_SSB, SIG_CW, SIG_FT8, SIG_POCSAG, SIG_ADSB, SIG_PIRATE, SIG_DECOY, SIG_DMR, SIG_LORA };
static const char *sig_type_names[] = {"FM BCST","VOICE","AM","SSB","CW","FT8","POCSAG","ADS-B","PIRATE","DECOY","DMR","LORA"};
typedef struct {
    const char *name; uint32_t lo, hi, span; int def_mode; float time_s;
    int types[6]; int ntypes;
} band_t;
static const band_t bands[] = {
    {"FM BROADCAST", 88000000u, 108000000u, 4000000u, MODE_WFM, 150, {SIG_FM,SIG_FM,SIG_PIRATE,SIG_FM,SIG_DECOY,0}, 5},
    {"AIRBAND",     118000000u, 137000000u, 2000000u, MODE_AM,  150, {SIG_AM,SIG_AM,SIG_ADSB,SIG_AM,SIG_DECOY,0}, 5},
    {"2M HAM",      144000000u, 148000000u, 1000000u, MODE_NFM, 140, {SIG_VOICE,SIG_FT8,SIG_CW,SIG_VOICE,SIG_DECOY,0}, 5},
    {"70CM HAM",    430000000u, 440000000u, 2000000u, MODE_NFM, 140, {SIG_VOICE,SIG_DMR,SIG_VOICE,SIG_FT8,SIG_DECOY,0}, 5},
    {"HF SHORTWAVE",  3500000u,  14350000u, 1000000u, MODE_SSB, 170, {SIG_SSB,SIG_CW,SIG_FT8,SIG_SSB,SIG_PIRATE,SIG_DECOY}, 6},
    {"900 ISM",     902000000u, 928000000u, 4000000u, MODE_NFM, 130, {SIG_POCSAG,SIG_LORA,SIG_VOICE,SIG_POCSAG,SIG_DECOY,0}, 5},
    {"NOAA WX",162400000u,162550000u,500000u,MODE_NFM,120,{SIG_VOICE,SIG_VOICE,SIG_CW,SIG_DECOY,0,0},4},
    {"GMRS",462550000u,467725000u,2000000u,MODE_NFM,130,{SIG_VOICE,SIG_DMR,SIG_VOICE,SIG_POCSAG,SIG_DECOY,0},5},
};
#define NBANDS 8
#define MAX_SIG 10
typedef struct {
    int alive, type, need_mode, decoded, decoy;
    double freq; uint32_t bw; float strength; // 0..1 peak
    float drift_hz_s, fade_ph, key_ph, seed;
    char call[12]; char msg[40];
} signal_t;
static signal_t sigs[MAX_SIG];
static int state = ST_TITLE, band_idx, settings_open, bright_pct = 100;
static double tune_hz = 98100000.0, center_hz = 98100000.0;
static int cur_mode = MODE_WFM;
static uint32_t cur_bw = 180000;
static float gain_db = 30.0f; static int gain_auto = 1;
static int ppm_corr;
static uint32_t sample_rate = 960000;
static const uint32_t rate_opts[] = {960000, 1024000, 1800000, 2048000, 2400000};
static int rate_idx;
static int score, hi_score, combo, combo_best, found, need_found;
static float time_left, scan_energy = 1.0f, decode_prog, quality, snr_db;
static int lock_idx = -1; static float lock_t;
static float banner_t; static char banner[40];
static float osd_until; static char osd_text[48];
static float state_t, prox_t;
static int real_mode;              // dongle streaming
static volatile int dongle_present;
static char dongle_info[64] = "NO DONGLE";
static volatile uint32_t iq_bytes_total, iq_drops;
static float eff_sps;
#define BINS 256
static float spec_bins[BINS], spec_smooth[BINS], spec_peak[BINS];
#define WF_ROWS 92
static uint8_t wf[WF_ROWS][BINS]; static int wf_head, wf_tick;
#define MAX_PART 512
typedef struct { int alive; float x, y, vx, vy, life, size; int r, g, b; } part_t;
static part_t parts[MAX_PART];
typedef struct { char call[12]; char type[10]; char msg[40]; uint32_t freq; int mode, pts; } card_t;
#define MAX_CARDS 16
static card_t cards[MAX_CARDS]; static int card_count, last_card = -1;
static char diag_log[2048]; static int diag_len;
static void diag(const char *s) {
    int n = (int)strlen(s);
    if (diag_len + n > 2000) { memmove(diag_log, diag_log + 1024, diag_len - 1024); diag_len -= 1024; }
    memcpy(diag_log + diag_len, s, n); diag_len += n; diag_log[diag_len] = 0;
    printf("%s", s);
}
static void osd(const char *s, float now) { snprintf(osd_text, sizeof(osd_text), "%s", s); osd_until = now + 2.2f; }
static void show_banner(const char *s) { snprintf(banner, sizeof(banner), "%.39s", s); banner_t = 2.4f; }
// demod-feel params shared sim->audio (volatile, audio task reads)
static volatile float dm_snr;        // 0..1
static volatile float dm_offset;     // -1..1 normalized tuning error
static volatile int dm_type, dm_mode_ok, dm_key; // keying envelope 0/1
static volatile float dm_strength;
static float sig_env(const signal_t *s, float t) {
    switch (s->type) {
    case SIG_CW: { // morse-ish keying from seed pattern
        int slot = (int)(t * 6.0f + s->seed * 10) & 15;
        return ((int)(s->seed * 65535) >> slot) & 1 ? 1.0f : 0.05f; }
    case SIG_FT8: { float ph = fmodf(t + s->seed * 15.0f, 15.0f); return ph < 12.6f ? 0.9f : 0.04f; }
    case SIG_POCSAG: { float ph = fmodf(t * 0.7f + s->seed * 7.0f, 3.0f); return ph < 0.55f ? 1.0f : 0.03f; }
    case SIG_DMR: { float ph=fmodf(t*16.0f+s->seed,1.0f); return ph<0.5f?0.95f:0.08f; }
    case SIG_LORA: { float ph=fmodf(t*0.5f+s->seed*4,4.0f); return ph<1.4f?0.85f:0.03f; }
    case SIG_ADSB: { float ph = fmodf(t * 2.0f + s->seed * 5.0f, 1.0f); return ph < 0.06f ? 1.0f : 0.02f; }
    case SIG_SSB: case SIG_VOICE: case SIG_AM: { // syllable envelope + QSB fade
        float syl = 0.45f + 0.55f * fabsf(sinf(t * 3.1f + s->seed * 20) * sinf(t * 0.83f + s->seed * 9));
        float qsb = s->type == SIG_SSB ? 0.55f + 0.45f * sinf(t * 0.35f + s->fade_ph) : 1.0f;
        return syl * qsb; }
    default: return 0.92f + 0.08f * sinf(t * 2.0f + s->seed * 30);
    }
}
static uint32_t sig_bw_for(int type) {
    switch (type) {
    case SIG_FM: case SIG_PIRATE: return 180000;
    case SIG_VOICE: return 12500; case SIG_AM: return 6000;
    case SIG_SSB: return 2700; case SIG_CW: return 400;
    case SIG_FT8: return 2500; case SIG_POCSAG: return 12500;
    case SIG_DMR: return 12500; case SIG_LORA: return 125000;
    case SIG_ADSB: return 1000000; default: return 25000;
    }
}
static int sig_mode_for(int type) {
    switch (type) {
    case SIG_FM: case SIG_PIRATE: return MODE_WFM;
    case SIG_AM: case SIG_ADSB: return MODE_AM;
    case SIG_SSB: case SIG_FT8: return MODE_SSB;
    case SIG_CW: return MODE_CW;
    default: return MODE_NFM;
    }
}
static const char *calls_pool[] = {"K7ORC","W7ELF","N0ISE","K9DX","W7AIR","N7PIR","K7FT8","W7PG","N7CW","K7ADS","W7HF","N0CALL"};
static const char *msgs_pool[] = {"CQ CQ DE ORC","WX 54F WIND NW","TRAFFIC ADVISORY","599 TU 73","GRID CN84","PAGE: GATE 7","SQUAWK 1200","NET TUE 1900","RST 57 QSB","BEACON 10W","APPROACH RWY 16","TEST TEST"};
static void gen_band(int bi, float t) {
    const band_t *b = &bands[bi];
    memset(sigs, 0, sizeof(sigs));
    found = 0; need_found = 0; decode_prog = 0; lock_idx = -1;
    for (int i = 0; i < b->ntypes && i < MAX_SIG; i++) {
        signal_t *s = &sigs[i];
        s->alive = 1; s->type = b->types[i]; s->seed = rndf();
        double frac = 0.12 + 0.76 * ((i + 0.5f + (rndf() - 0.5f) * 0.7f) / b->ntypes);
        s->freq = b->lo + (b->hi - b->lo) * frac;
        // snap to plausible channel raster
        double raster = (s->type == SIG_FM || s->type == SIG_PIRATE) ? 200000 :
                        (s->type == SIG_SSB || s->type == SIG_CW || s->type == SIG_FT8) ? 1000 : 12500;
        s->freq = floor(s->freq / raster) * raster + (s->type == SIG_FM ? 100000 : 0);
        s->bw = sig_bw_for(s->type); s->need_mode = sig_mode_for(s->type);
        s->strength = 0.45f + rndf() * 0.5f - bi * 0.03f;
        if (s->strength < 0.3f) s->strength = 0.3f;
        s->decoy = (s->type == SIG_DECOY);
        if (s->type == SIG_PIRATE) s->drift_hz_s = (rndf() - 0.5f) * 3000.0f;
        if (s->type == SIG_SSB) s->fade_ph = rndf() * TAU_F;
        snprintf(s->call, sizeof(s->call), "%s", calls_pool[(int)(rndf() * 12) % 12]);
        snprintf(s->msg, sizeof(s->msg), "%s", msgs_pool[(int)(rndf() * 12) % 12]);
        if (!s->decoy) need_found++;
    }
    // interference carriers (not targets)
    for (int i = b->ntypes; i < b->ntypes + 2 && i < MAX_SIG; i++) {
        signal_t *s = &sigs[i];
        s->alive = 1; s->type = SIG_DECOY; s->decoy = 1; s->seed = rndf();
        s->freq = b->lo + (b->hi - b->lo) * (0.08 + rndf() * 0.84);
        s->bw = 50000; s->need_mode = MODE_NFM; s->strength = 0.35f + rndf() * 0.3f;
        snprintf(s->call, sizeof(s->call), "QRM"); snprintf(s->msg, sizeof(s->msg), "INTERFERENCE");
    }
    tune_hz = (b->lo + b->hi) / 2.0; center_hz = tune_hz;
    cur_mode = b->def_mode; cur_bw = mode_bw_def[cur_mode];
    time_left = b->time_s; scan_energy = 1.0f;
    (void)t;
}
static double span_hz(void) { return real_mode ? (double)sample_rate : (double)bands[band_idx].span; }
static void spec_compute_sim(float t) {
    double span = span_hz(), lo = center_hz - span / 2;
    for (int i = 0; i < BINS; i++) {
        double f = lo + span * i / (BINS - 1);
        float v = 0.12f + hash2(i, (int)(t * 30)) * 0.06f;
        { float ch=(float)((f-lo)/span-0.5f)*3.0f; v += 0.05f * expf(-ch*ch); }
        for (int k = 0; k < MAX_SIG; k++) {
            signal_t *s = &sigs[k]; if (!s->alive) continue;
            double df = f - s->freq; if (fabs(df) > s->bw*3 + span/BINS*4) continue; // perf skip
            float env = sig_env(s, t);
            float shape = 0;
            double bw = s->bw;
            if (s->type == SIG_FT8) { // comb of tones in 2.5k
                for (int tone = 0; tone < 8; tone++) {
                    double tf = s->freq + tone * 300.0;
                    shape += expf(-((float)((f-tf)/(span/BINS*1.2)))*((float)((f-tf)/(span/BINS*1.2)))) * 0.5f;
                }
                if (shape > 1) shape = 1;
            } else if (s->type == SIG_SSB) { // upper sideband only
                shape = (df > 300 && df < bw) ? expf(-((float)((df-bw*0.45)/(bw*0.5)))*((float)((df-bw*0.45)/(bw*0.5)))) : 0;
            } else if (s->type == SIG_FM || s->type == SIG_PIRATE) { // flat-top wide
                shape = expf(-((float)(df/(bw*0.62)))*((float)(df/(bw*0.62)))*((float)(df/(bw*0.62)))*((float)(df/(bw*0.62))));
            } else {
                shape = expf(-((float)(df/(bw*0.5+span/BINS)))*((float)(df/(bw*0.5+span/BINS))));
            }
            float amp = s->strength * env * shape;
            if (s->decoded) amp *= 0.35f;
            if (amp > v) v = amp + v * 0.3f;
        }
        spec_bins[i] = clampf(v, 0, 1);
    }
}
static void wf_push(void) {
    for (int i = 0; i < BINS; i++) {
        spec_smooth[i] = spec_smooth[i] * 0.55f + spec_bins[i] * 0.45f;
        if(spec_smooth[i]>spec_peak[i])spec_peak[i]=spec_smooth[i]; else spec_peak[i]*=0.985f;
        wf[wf_head][i] = (uint8_t)(powf(clampf(spec_smooth[i], 0, 1), 0.72f) * 255);
    }
    wf_head = (wf_head + 1) % WF_ROWS;
}
static void spawn_burst(float x, float y, int n, int r, int g, int b) {
    for (int i = 0; i < MAX_PART && n > 0; i++) if (!parts[i].alive) {
        float a = rndf() * TAU_F, sp = 30 + rndf() * 170;
        parts[i] = (part_t){1, x, y, cosf(a) * sp, sinf(a) * sp, 0.5f + rndf() * 0.8f, 1 + rndf() * 2.2f, r, g, b};
        n--;
    }
}
static int count_parts(void) { int n = 0; for (int i = 0; i < MAX_PART; i++) n += parts[i].alive; return n; }
static int count_signals(void) { int n = 0; for (int i = 0; i < MAX_SIG; i++) n += sigs[i].alive && !sigs[i].decoded; return n; }

// ---------- FFT (radix-2 iterative, 1024) + real-RF DSP ----------
#define FFT_N 1024
static float fft_re[FFT_N], fft_im[FFT_N];
static void fft1024(float *re, float *im) {
    for (int i = 1, j = 0; i < FFT_N; i++) {
        int bit = FFT_N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= FFT_N; len <<= 1) {
        float ang = -TAU_F / len, wr = cosf(ang), wi = sinf(ang);
        for (int i = 0; i < FFT_N; i += len) {
            float cwr = 1, cwi = 0;
            for (int k = 0; k < len / 2; k++) {
                int u = i + k, v = u + len / 2;
                float vr = re[v] * cwr - im[v] * cwi, vi = re[v] * cwi + im[v] * cwr;
                re[v] = re[u] - vr; im[v] = im[u] - vi;
                re[u] += vr; im[u] += vi;
                float nwr = cwr * wr - cwi * wi; cwi = cwr * wi + cwi * wr; cwr = nwr;
            }
        }
    }
}
// IQ ring (CU8 interleaved) filled by driver callback, drained by DSP
#define IQ_RING (1 << 18)
static uint8_t *iq_ring; static volatile uint32_t iq_head, iq_tail;
static void iq_push(const uint8_t *data, size_t bytes) {
    if (!iq_ring) return;
    for (size_t i = 0; i < bytes; i++) {
        uint32_t nxt = (iq_head + 1) & (IQ_RING - 1);
        if (nxt == iq_tail) { iq_drops++; return; }
        iq_ring[iq_head] = data[i]; iq_head = nxt;
    }
    iq_bytes_total += (uint32_t)bytes;
}
// real demod audio ring (float 24k) DSP -> audio task
#define RA_RING 16384
static float ra_ring[RA_RING]; static volatile uint32_t ra_head, ra_tail;
static void ra_push(float v) {
    uint32_t nxt = (ra_head + 1) & (RA_RING - 1);
    if (nxt != ra_tail) { ra_ring[ra_head] = v; ra_head = nxt; }
}
static float ra_pop(int *ok) {
    if (ra_tail == ra_head) { *ok = 0; return 0; }
    *ok = 1; float v = ra_ring[ra_tail]; ra_tail = (ra_tail + 1) & (RA_RING - 1); return v;
}
// channelizer state: NCO mix (tune-center), boxcar decimate to ~120k,
// 5-tap MA decimate x5 to 24k, demod by mode
static double nco_ph; static float bb_i[8], bb_q[8]; static int bb_idx;
static float prev_ph, deemph, agc_gain = 1.0f;
static volatile double dsp_offset_hz; // tune - center, updated by UI
static void dsp_iq_block(const uint8_t *iq, int nsamp) {
    int dec1 = (int)(sample_rate / 120000); if (dec1 < 1) dec1 = 1;
    double inc = -TAU_F * dsp_offset_hz / (double)sample_rate;
    static float acc_i, acc_q; static int acc_n;
    for (int n = 0; n < nsamp; n++) {
        float i = (iq[n * 2] - 127.5f) / 127.5f, q = (iq[n * 2 + 1] - 127.5f) / 127.5f;
        float c = cosf((float)nco_ph), s = sinf((float)nco_ph);
        nco_ph += inc; if (nco_ph > TAU_F) nco_ph -= TAU_F; if (nco_ph < -TAU_F) nco_ph += TAU_F;
        acc_i += i * c - q * s; acc_q += i * s + q * c;
        if (++acc_n >= dec1) {
            float bi = acc_i / dec1, bq = acc_q / dec1; acc_i = acc_q = 0; acc_n = 0;
            bb_i[bb_idx & 7] = bi; bb_q[bb_idx & 7] = bq; bb_idx++;
            if ((bb_idx % 5) == 0) { // 120k -> 24k
                float fi = 0, fq = 0;
                for (int k = 0; k < 5; k++) { fi += bb_i[(bb_idx - 1 - k) & 7]; fq += bb_q[(bb_idx - 1 - k) & 7]; }
                fi /= 5; fq /= 5;
                float out = 0;
                float mag = sqrtf(fi * fi + fq * fq);
                float ph = atan2f(fq, fi);
                float dph = ph - prev_ph; prev_ph = ph;
                while (dph > PI_F) dph -= TAU_F;
                while (dph < -PI_F) dph += TAU_F;
                switch (cur_mode) {
                case MODE_WFM: out = dph * 2.2f; deemph += (out - deemph) * 0.18f; out = deemph; break;
                case MODE_NFM: out = dph * 5.0f; deemph += (out - deemph) * 0.35f; out = deemph; break;
                case MODE_AM: out = (mag - 0.12f) * 3.0f; break;
                case MODE_SSB: out = fi * 2.4f; break;
                case MODE_CW: out = fi * 2.4f; break;
                }
                // slow AGC
                float a = fabsf(out);
                agc_gain += ((a > 0.85f) ? -0.002f : (a < 0.25f ? 0.0004f : 0));
                agc_gain = clampf(agc_gain, 0.25f, 3.0f);
                ra_push(soft_clip(out * agc_gain) * 0.9f);
            }
        }
    }
}
static void dsp_fft_from_ring(void) {
    if (!iq_ring) return;
    uint32_t avail = (iq_head - iq_tail) & (IQ_RING - 1);
    if (avail < FFT_N * 2) return;
    uint32_t start = (iq_head - FFT_N * 2) & (IQ_RING - 1);
    for (int n = 0; n < FFT_N; n++) {
        float w = 0.5f - 0.5f * cosf(TAU_F * n / (FFT_N - 1)); // Hann
        fft_re[n] = ((iq_ring[(start + n * 2) & (IQ_RING - 1)] - 127.5f) / 127.5f) * w;
        fft_im[n] = ((iq_ring[(start + n * 2 + 1) & (IQ_RING - 1)] - 127.5f) / 127.5f) * w;
    }
    fft1024(fft_re, fft_im);
    for (int i = 0; i < BINS; i++) {
        float best = 0;
        for (int k = 0; k < FFT_N / BINS; k++) {
            int idx = (i * (FFT_N / BINS) + k + FFT_N / 2) & (FFT_N - 1); // fftshift
            float m = fft_re[idx] * fft_re[idx] + fft_im[idx] * fft_im[idx];
            if (m > best) best = m;
        }
        float db = 10.0f * log10f(best + 1e-9f); // ~-90..0
        spec_bins[i] = clampf((db + 72.0f) / 58.0f, 0, 1);
    }
}
// drain IQ ring through demod; called from audio task (core1) in real mode
static void dsp_drain(void) {
    if (!iq_ring) return;
    static uint8_t blk[8192];
    for (int iter = 0; iter < 4; iter++) {
        uint32_t avail = (iq_head - iq_tail) & (IQ_RING - 1);
        if (avail < 4096) return;
        int n = 4096;
        for (int i = 0; i < n; i++) { blk[i] = iq_ring[iq_tail]; iq_tail = (iq_tail + 1) & (IQ_RING - 1); }
        dsp_iq_block(blk, n / 2);
    }
}
// ---------- demod-feel audio synth (sim) + real passthrough ----------
static float a_ph1, a_ph2, a_lp, a_lp2, a_t;
static void audio_render(float *out, int n) {
    float vol = aud_vol_pct / 100.0f;
    for (int i = 0; i < n; i++) {
        a_t += 1.0f / AUD_SR;
        float v = 0;
        if (aud_mode == 2) { out[i] = 0; continue; }
        if (real_mode) {
            int ok; float r = ra_pop(&ok);
            v = ok ? r : aud_noise() * 0.015f;
            out[i] = soft_clip(v * 1.1f) * 0.92f * vol;
            continue;
        }
        float snr = dm_snr, off = dm_offset;
        float noise = aud_noise();
        a_lp += (noise - a_lp) * (0.08f + 0.25f * (1.0f - snr));
        float static_lvl = (0.30f * (1.0f - snr * 0.85f) + 0.02f) * (snr>0.75f?0.35f:1.0f); // squelch
        v += a_lp * static_lvl;
        float sig = 0;
        float key = dm_key ? 1.0f : 0.0f;
        switch (dm_type) {
        case SIG_FM: case SIG_PIRATE: { // music: chord arp, muffled off-center
            static const float notes[8] = {220, 261.6f, 329.6f, 392, 440, 392, 329.6f, 261.6f};
            int idx = ((int)(a_t * 2.2f)) & 7;
            a_ph1 += TAU_F * notes[idx] / AUD_SR;
            a_ph2 += TAU_F * notes[idx] * 2.0f / AUD_SR;
            sig = sinf(a_ph1) * 0.55f + sinf(a_ph2) * 0.18f;
            float muff = clampf(1.0f - fabsf(off) * 1.6f, 0.05f, 1.0f);
            a_lp2 += (sig - a_lp2) * (0.03f + 0.5f * muff);
            sig = a_lp2 * (dm_mode_ok ? 1.0f : 0.45f);
            break; }
        case SIG_VOICE: case SIG_AM: case SIG_SSB: case SIG_ADSB: { // voice-ish formant
            float base = 118.0f + 26.0f * sinf(a_t * 1.7f);
            if (dm_type == SIG_SSB) base += off * 320.0f;       // classic SSB pitch shift
            if (!dm_mode_ok) base *= 0.62f;                      // garbled wrong mode
            a_ph1 += TAU_F * base / AUD_SR;
            float saw = 2.0f * (a_ph1 / TAU_F - floorf(a_ph1 / TAU_F + 0.5f));
            float syl = 0.4f + 0.6f * fabsf(sinf(a_t * 3.4f) * sinf(a_t * 0.9f + 1));
            a_lp2 += (saw - a_lp2) * (dm_type == SIG_AM ? 0.10f : 0.22f);
            sig = a_lp2 * syl * (dm_mode_ok ? 0.85f : 0.4f);
            break; }
        case SIG_CW: {
            float pitch = 620.0f + off * 900.0f; if (pitch < 120) pitch = 120;
            a_ph1 += TAU_F * pitch / AUD_SR;
            sig = sinf(a_ph1) * 0.7f * key * (dm_mode_ok ? 1.0f : 0.35f);
            break; }
        case SIG_FT8: {
            float tone = 900.0f + 300.0f * sinf(a_t * 6.25f * TAU_F * 0.16f) + off * 500.0f;
            a_ph1 += TAU_F * tone / AUD_SR;
            sig = sinf(a_ph1) * 0.45f * key;
            break; }
        case SIG_POCSAG: {
            float f = ((int)(a_t * 8) & 1) ? 2400.0f : 1200.0f;
            a_ph1 += TAU_F * f / AUD_SR;
            sig = (sinf(a_ph1) > 0 ? 0.4f : -0.4f) * key;
            break; }
        case SIG_DMR: a_ph1+=TAU_F*((int)(a_t*16)&1?1800:900)/AUD_SR; sig=(sinf(a_ph1)>0?0.35f:-0.35f)*key; break;
        case SIG_LORA: { float f=600+fmodf(a_t*2.0f,1.0f)*1800+off*400; a_ph1+=TAU_F*f/AUD_SR; sig=sinf(a_ph1)*0.5f*key; break; }
        default: sig = 0; break;
        }
        v += sig * snr * 0.85f * dm_strength;
        out[i] = soft_clip(v * 1.15f) * 0.92f * vol;
    }
}
static void audio_engine_init(void) { a_ph1 = a_ph2 = a_lp = a_lp2 = a_t = 0; }

// ---------- game logic ----------
#ifndef SIGNAL_HOST
static void save_settings(void); static void save_progress(void);
static void haptic(uint8_t effect, int min_gap_ms); static void set_brightness(int pct);
static void sdr_apply_settings(void); static void sdr_request_retune(void);
static void return_to_launcher(void);
#else
static void save_settings(void) {} static void save_progress(void) {}
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
static void sdr_apply_settings(void) {} static void sdr_request_retune(void) {}
static void return_to_launcher(void) { diag("LAUNCHER (host no-op)\n"); }
#endif
static float g_t; static int spec_tick; static int log_scroll;
static int nearest_signal(double *err_hz) {
    int best = -1; double be = 1e18;
    for (int i = 0; i < MAX_SIG; i++) {
        if (!sigs[i].alive || sigs[i].decoded) continue;
        double e = fabs(tune_hz - sigs[i].freq);
        if (e < be) { be = e; best = i; }
    }
    if (err_hz) *err_hz = be;
    return best;
}
static void fmt_freq(char *buf, size_t n, double hz) {
    if (hz >= 1000000.0) snprintf(buf, n, "%.4f MHZ", hz / 1e6);
    else snprintf(buf, n, "%.1f KHZ", hz / 1e3);
}
static void start_band(int bi) {
    band_idx = bi; gen_band(bi, g_t); state = ST_PLAY; state_t = 0;
    char buf[48]; snprintf(buf, sizeof(buf), "%s  FIND %d", bands[bi].name, need_found);
    show_banner(buf);
    diag(buf); diag("\n");
    if (real_mode) sdr_request_retune();
}
static void start_run(void) { score = 0; combo = 0; combo_best = 0; start_band(band_idx); }
static void complete_decode(int idx) {
    signal_t *s = &sigs[idx];
    s->decoded = 1; found++;
    combo++; if (combo > combo_best) combo_best = combo;
    int mult = 1 + combo / 4; if (mult > 4) mult = 4;
    int pts = (int)((400 + snr_db * 18 + time_left * 2) * mult);
    score += pts; time_left += 6.0f; // decode time bonus
    if (card_count < MAX_CARDS) {
        card_t *c = &cards[card_count];
        snprintf(c->call, sizeof(c->call), "%s", s->call);
        snprintf(c->type, sizeof(c->type), "%s", sig_type_names[s->type]);
        snprintf(c->msg, sizeof(c->msg), "%s", s->msg);
        c->freq = (uint32_t)s->freq; c->mode = cur_mode; c->pts = pts;
        last_card = card_count++;
    }
    spawn_burst(180, 150, 160, 120, 255, 190);
    static const int bf[] = {880, 1175, 1568, 2093}, bm[] = {70, 70, 70, 160};
    buzz_seq(bf, bm, 4); haptic(0x01, 0);
    state = ST_CARD; state_t = 0; decode_prog = 0;
    save_progress();
    char buf[80]; snprintf(buf, sizeof(buf), "DECODED %s +%d\n", s->call, pts); diag(buf);
}
static void game_update(float dt) {
    state_t += dt;
    if (banner_t > 0) banner_t -= dt;
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        p->x += p->vx * dt; p->y += p->vy * dt; p->vy += 60 * dt; p->life -= dt;
        if (p->life <= 0) p->alive = 0;
    }
    if (state == ST_TITLE) { // attract: slow auto-tune sweep over sim band
        if (!sigs[0].alive) gen_band(band_idx, g_t);
        { const band_t *b=&bands[band_idx]; double mid=(b->lo+b->hi)/2.0;
          tune_hz = mid + sinf(g_t*0.11f)*(b->hi-b->lo)*0.3; center_hz=tune_hz; cur_mode=b->def_mode; }
        if (!real_mode && ((++spec_tick & 1) == 0 || state==ST_CARD)) spec_compute_sim(g_t); // 30Hz spectrum, 60fps render
        dm_type = SIG_FM; dm_snr = 0.55f; dm_strength = 0.8f; dm_mode_ok = 1; dm_offset = sinf(g_t * 0.11f) * 0.3f; dm_key = 1;
    }
    if (state != ST_PLAY && state != ST_CARD) {
        if ((++wf_tick & 1) == 0) wf_push();
        return;
    }
    // drift pirate etc
    for (int i = 0; i < MAX_SIG; i++) if (sigs[i].alive && sigs[i].drift_hz_s)
        sigs[i].freq += sigs[i].drift_hz_s * dt;
    if (state == ST_PLAY) {
        time_left -= dt;
        scan_energy = clampf(scan_energy + dt * 0.03f, 0, 1);
        if (time_left <= 0) {
            state = ST_OVER; state_t = 0;
            if (score > hi_score) { hi_score = score; save_progress(); }
            static const int bf[] = {392, 330, 262}, bm[] = {140, 140, 260};
            buzz_seq(bf, bm, 3);
        }
    }
    // lock / quality
    double err; int idx = nearest_signal(&err);
    lock_idx = -1; quality = 0; snr_db = 0;
    if (idx >= 0) {
        signal_t *s = &sigs[idx];
        double tol = s->bw * 0.75 + mode_step[cur_mode];
        if (err < tol * 2.2) {
            lock_idx = idx;
            float center_q = clampf(1.0f - (float)(err / tol), 0, 1);
            float mode_q = (cur_mode == s->need_mode) ? 1.0f :
                           ((cur_mode == MODE_NFM && s->need_mode == MODE_WFM) ||
                            (cur_mode == MODE_WFM && s->need_mode == MODE_NFM)) ? 0.45f : 0.12f;
            float bw_q = clampf(1.0f - fabsf(log2f((float)cur_bw / (float)s->bw)) * 0.28f, 0.15f, 1.0f);
            float env = sig_env(s, g_t);
            quality = center_q * mode_q * bw_q * (0.35f + 0.65f * env);
            snr_db = 4 + quality * 30 * s->strength;
            dm_type = s->type; dm_mode_ok = (cur_mode == s->need_mode);
            dm_offset = clampf((float)((tune_hz - s->freq) / (s->bw * 0.75 + 1)), -1.5f, 1.5f);
            dm_snr = clampf(quality * 1.25f, 0, 1); dm_strength = s->strength;
            dm_key = env > 0.25f;
            // geiger proximity buzzer
            prox_t -= dt;
            if (prox_t <= 0 && state == ST_PLAY) {
                float closeness = clampf(1.0f - (float)(err / (tol * 2.2)), 0, 1);
                prox_t = lerpf(0.85f, 0.09f, closeness);
                buzz(900 + (int)(1400 * closeness), 18);
                if (closeness > 0.75f) haptic(0x07, 160);
            }
            if (state == ST_PLAY && !s->decoy && quality > 0.52f) {
                decode_prog += dt * quality * 0.55f;
                if (decode_prog >= 1.0f) complete_decode(idx);
            } else if (state == ST_PLAY) {
                decode_prog = clampf(decode_prog - dt * 0.25f, 0, 1);
            }
        }
    }
    if (lock_idx < 0) { dm_snr = 0.04f; dm_strength = 0.4f; dm_key = 0; dm_offset = 0; }
    if (!real_mode && ((++spec_tick & 1) == 0 || state==ST_CARD)) spec_compute_sim(g_t); // 30Hz spectrum, 60fps render
    if ((++wf_tick & 1) == 0) wf_push();
    dsp_offset_hz = tune_hz - center_hz;
}
// ---------- input ----------
static int touch_held_ms, last_detent_ms;
static void tune_by_detents(int detents, float velocity_det_s) {
    if (!detents) return;
    // Shared-controls velocity acceleration: slow spin = fine 1x mode_step
    // per detent; fast spin = coarse sweep (up to 25x per detent).
    float speed = fabsf(velocity_det_s);
    int mult = speed > 55 ? 25 : speed > 35 ? 12 : speed > 20 ? 5 :
               speed > 10 ? 2 : 1;
    double step = (double)mode_step[cur_mode] * mult;
    tune_hz += detents * step;
    const band_t *b = &bands[band_idx];
    if (!real_mode) tune_hz = clampf((float)tune_hz, (float)b->lo, (float)b->hi);
    else tune_hz = clampf((float)tune_hz, 500000.0f, 1750000000.0f);
    // window follows tune
    double span = span_hz();
    if (tune_hz > center_hz + span * 0.38) center_hz = tune_hz - span * 0.38;
    if (tune_hz < center_hz - span * 0.38) center_hz = tune_hz + span * 0.38;
    if (real_mode) sdr_request_retune();
    buzz(1500, 8); haptic(0x07, 45);
}
static void handle_input(int detents, float velocity_det_s, int touching, int tx, int ty, int touch_edge, float dt) {
    if (settings_open) {
        if (detents) { // knob = volume
            aud_vol_pct = clampf(aud_vol_pct + detents * 10, 0, 100);
            buzz(1200 + aud_vol_pct * 8, 25);
        }
        if (touch_edge) {
            // zones centered on drawn rows (VOLUME 88, AUDIO 134, BUZZER 160,
            // GAIN 186, GAIN/PPM 212, RATE 238, LAUNCHER 264, CLOSE 290)
            if (ty > 78 && ty < 121) { // volume - / +
                if (tx > 270) aud_vol_pct = clampf(aud_vol_pct + 10, 0, 100);
                else if (tx < 90) aud_vol_pct = clampf(aud_vol_pct - 10, 0, 100);
            }
            else if (ty >= 121 && ty < 147) aud_mode = (aud_mode + 1) % 3;
            else if (ty >= 147 && ty < 173) buzzer_on = !buzzer_on;
            else if (ty >= 173 && ty < 199) { gain_auto = !gain_auto; sdr_apply_settings(); }
            else if (ty >= 199 && ty < 225) { // gain/ppm row: left gain- mid ppm cycle right gain+
                if (tx < 120) { gain_db = clampf(gain_db - 3, 0, 49); gain_auto = 0; }
                else if (tx > 240) { gain_db = clampf(gain_db + 3, 0, 49); gain_auto = 0; }
                else ppm_corr = ppm_corr >= 20 ? -20 : ppm_corr + 5;
                sdr_apply_settings();
            }
            else if (ty >= 225 && ty < 251) { rate_idx = (rate_idx + 1) % 5; sample_rate = rate_opts[rate_idx]; sdr_apply_settings(); }
            else if (ty >= 251 && ty < 277) return_to_launcher();
            else if (ty >= 277) { settings_open = 0; save_settings(); }
            buzz(1400, 20);
        }
        return;
    }
    if (touch_edge && tx > 272 && ty > 44 && ty < 92) { settings_open = 1; buzz(1400, 25); return; }
    if (state == ST_TITLE) {
        if (detents) { band_idx = (band_idx + (detents > 0 ? 1 : NBANDS - 1)) % NBANDS; gen_band(band_idx,g_t); buzz(1300,20); }
        if (touch_edge) {
            if (ty > 250 && ty < 292) state = ST_HOWTO;
            else if (ty >= 292) state = ST_LOG;
            else start_run();
            buzz(1568, 40);
        }
        return;
    }
    if (state == ST_HOWTO || state == ST_LOG) {
        if (detents && state==ST_LOG) log_scroll=clampf(log_scroll+(detents>0?1:-1),0,card_count>9?card_count-9:0);
        else if (touch_edge) state = ST_TITLE;
        return;
    }
    if (state == ST_CARD) {
        if (touch_edge && state_t > 0.4f) {
            if (found >= need_found) {
                if (band_idx + 1 < NBANDS) { state = ST_BANDCLEAR; state_t = 0; }
                else { state = ST_OVER; state_t = 0; if (score > hi_score) { hi_score = score; save_progress(); } }
            } else state = ST_PLAY;
        }
        return;
    }
    if (state == ST_BANDCLEAR) {
        if (touch_edge && state_t > 0.4f) start_band(band_idx + 1);
        return;
    }
    if (state == ST_OVER) {
        if (touch_edge && state_t > 0.8f) state = ST_TITLE;
        return;
    }
    // ST_PLAY
    tune_by_detents(detents, velocity_det_s);
    if (touching) touch_held_ms += (int)(dt * 1000); else touch_held_ms = 0;
    if (touch_edge) {
        if (ty > 258 && ty < 296) { // mode pills
            int m = (tx - 38) / 57; // first-contact rim taps clamp to end pills
            if (m < 0) m = 0;
            if (m >= MODE_COUNT) m = MODE_COUNT - 1;
            {
                cur_mode = m; cur_bw = mode_bw_def[m];
                buzz(1100 + m * 180, 30); haptic(0x07, 0);
            }
        } else if (ty >= 296) { // BW - / +
            if (tx < 180) cur_bw = cur_bw > 600 ? cur_bw / 2 : cur_bw;
            else cur_bw = cur_bw < 200000 ? cur_bw * 2 : cur_bw;
            buzz(1000, 25);
        } else if (ty > 70 && ty < 256 && tx > 30 && tx < 330) { // tap peak to tune
            double span = span_hz();
            tune_hz = center_hz - span / 2 + span * (tx - 34) / 292.0;
            buzz(1700, 20); haptic(0x01, 0);
            if (real_mode) sdr_request_retune();
        }
    }
    // hold center = scan assist toward nearest target
    if (touching && touch_held_ms > 420 && tx > 140 && tx < 220 && ty > 150 && ty < 256 && scan_energy > 0) {
        double err; int idx = nearest_signal(&err);
        if (idx >= 0 && !sigs[idx].decoy) {
            double dir = sigs[idx].freq > tune_hz ? 1 : -1;
            tune_hz += dir * span_hz() * 0.22 * dt;
            center_hz += (tune_hz - center_hz) * dt * 2.0;
            scan_energy -= dt * 0.16f;
            if (real_mode) sdr_request_retune();
        }
    }
}

// ---------- render ----------
#define SPEC_X 34
#define SPEC_W 292
#define SPEC_Y 78
#define SPEC_H 80
#define WF_Y 160
static void draw_spectrum_wf(float t) {
    // frame
    rect(SPEC_X - 2, SPEC_Y - 2, SPEC_W + 4, SPEC_H + WF_ROWS + 6, C(4, 10, 22));
    // grid
    for (int i = 1; i < 8; i++) {
        int x = SPEC_X + SPEC_W * i / 8;
        for(int y=SPEC_Y;y<WF_Y+WF_ROWS;y+=2) px(x,y,C(18,44,58));
    }
    for (int i = 1; i < 4; i++) {
        int y = SPEC_Y + SPEC_H * i / 4;
        for(int x=SPEC_X;x<SPEC_X+SPEC_W;x+=2) px(x,y,C(18,44,58));
    }
    // waterfall (newest row at top)
    for (int row = 0; row < WF_ROWS; row++) {
        int src = (wf_head - 1 - row + WF_ROWS * 2) % WF_ROWS;
        int y = WF_Y + row;
        uint16_t *dst = &g_fb[y * W + SPEC_X];
        for (int x = 0; x < SPEC_W; x++) {
            int bin = xbin_lut[x];
            dst[x] = turbo_lut[wf[src][bin]];
        }
    }
    // spectrum filled glow trace
    for (int x = 0; x < SPEC_W; x++) {
        int bin = xbin_lut[x];
        float v = spec_smooth[bin];
        int top = SPEC_Y + SPEC_H - (int)(v * (SPEC_H - 4));
        for (int y = top + 3; y < SPEC_Y + SPEC_H; y += 3)
            px(SPEC_X + x, y, C(0,42,72)); // fast fill, no blend
        int pk = SPEC_Y + SPEC_H - (int)(spec_peak[bin] * (SPEC_H - 4));
        add_px(SPEC_X + x, pk, 255, 190, 60); // peak-hold trace
        add_px(SPEC_X + x, top, 120, 255, 255);
        add_px(SPEC_X + x, top + 1, 40, 220, 255);
        add_px(SPEC_X + x, top - 1, 60, 180, 220);
    }
    // tune marker + BW window
    double span = span_hz();
    int mx = SPEC_X + (int)((tune_hz - (center_hz - span / 2)) / span * SPEC_W);
    int bwpx = (int)(cur_bw / span * SPEC_W); if (bwpx < 3) bwpx = 3; if (bwpx > SPEC_W) bwpx = SPEC_W;
    for (int y = SPEC_Y; y < WF_Y + WF_ROWS; y += 3) {
        blend_px(mx - bwpx / 2, y, 255, 220, 90, 120);
        blend_px(mx + bwpx / 2, y, 255, 220, 90, 120);
    }
    glow_line(mx, SPEC_Y - 4, mx, WF_Y + WF_ROWS, 255, 230, 120, 0.95f);
    // lock bracket
    if (lock_idx >= 0 && state == ST_PLAY) {
        signal_t *s = &sigs[lock_idx];
        int lx = SPEC_X + (int)((s->freq - (center_hz - span / 2)) / span * SPEC_W);
        int c = s->decoy ? 255 : 120, cg = s->decoy ? 90 : 255;
        glow_line(lx - 10, SPEC_Y + 6, lx - 4, SPEC_Y + 6, c, cg, 140, 0.9f);
        glow_line(lx + 4, SPEC_Y + 6, lx + 10, SPEC_Y + 6, c, cg, 140, 0.9f);
        glow_line(lx, SPEC_Y + 2, lx, SPEC_Y + 12, c, cg, 140, 0.9f);
    }
    { char fb[32]; fmt_freq(fb,sizeof(fb),center_hz-span/2); draw_text(SPEC_X+2,SPEC_Y+2,fb,1,150,210,240);
      fmt_freq(fb,sizeof(fb),center_hz+span/2); draw_text(SPEC_X+SPEC_W-text_w(fb,1)-2,SPEC_Y+2,fb,1,150,210,240); }
    (void)t;
}
static void draw_hud(float t) {
    char buf[64];
    draw_text_c(180, 12, bands[band_idx].name, 2, 140, 220, 255);
    fmt_freq(buf, sizeof(buf), tune_hz);
    draw_text_c(180, 30, buf, 3, 240, 252, 255);
    snprintf(buf, sizeof(buf), "%s %s", real_mode ? "REAL RF" : "SIM", mode_names[cur_mode]);
    draw_text_c(180, 54, buf, 2, real_mode ? 140 : 255, real_mode ? 255 : 214, real_mode ? 170 : 110);
    snprintf(buf, sizeof(buf), "%d", score);
    draw_text_c(54, 24, buf, 2, 255, 236, 170);
    draw_text_c(58, 42, "SCORE", 1, 160, 200, 230);
    int tl = (int)ceilf(time_left); if (tl < 0) tl = 0;
    snprintf(buf, sizeof(buf), "%d:%02d", tl / 60, tl % 60);
    draw_text_c(58, 54, buf, 2, time_left < 20 ? 255 : 200, time_left < 20 ? 110 : 240, 200);
    // mode pills
    for (int m = 0; m < MODE_COUNT; m++) {
        int x = 38 + m * 57;
        int sel = m == cur_mode;
        panel(x, 260, 52, 34);
        if (sel) rect(x + 2, 262, 48, 30, C(14, 70, 90));
        draw_text_c(x + 26, 270, mode_names[m], 2, sel ? 160 : 150, sel ? 255 : 200, sel ? 255 : 230);
    }
    // bottom: BW / SNR / decode
    snprintf(buf, sizeof(buf), "BW %luk", (unsigned long)(cur_bw / 1000));
    draw_text_c(104, 306, buf, 2, 170, 220, 255);
    snprintf(buf, sizeof(buf), "SNR %.0fDB", snr_db);
    draw_text_c(192, 306, buf, 2, quality > 0.52f ? 140 : 200, 255, quality > 0.52f ? 170 : 220);
    snprintf(buf, sizeof(buf), "%d/%d x%d", found, need_found, 1+combo/4>4?4:1+combo/4);
    draw_text_c(262, 306, buf, 2, 255, 236, 170);
    // decode progress + scan energy bars
    rect(90, 326, 180, 7, C(30, 50, 80));
    rect(90, 326, (int)(180 * clampf(decode_prog, 0, 1)), 7, C(90, 255, 170));
    rect(90, 337, 180, 4, C(30, 44, 70));
    rect(90, 337, (int)(180 * clampf(scan_energy, 0, 1)), 4, C(255, 210, 90));
    if (lock_idx>=0 && state==ST_PLAY) { signal_t *s=&sigs[lock_idx]; char hb[48];
        if (s->decoy) snprintf(hb,sizeof(hb),"DECOY - MOVE ON");
        else if (cur_mode!=s->need_mode) snprintf(hb,sizeof(hb),"TRY %s MODE",mode_names[s->need_mode]);
        else if (quality<=0.52f) snprintf(hb,sizeof(hb),"%s CENTER + BW",tune_hz<s->freq?"TUNE UP":"TUNE DOWN");
        else snprintf(hb,sizeof(hb),"LOCKED - DECODING");
        draw_text_c(180,262-14,hb,1,255,230,150); }
    if (real_mode) { char db[64]; snprintf(db,sizeof(db),"RF %.2fMSPS DROP %u",(double)eff_sps/1e6,(unsigned)iq_drops); draw_text_c(180,66,db,1,140,255,190); }
    if (banner_t > 0) {
        float f = clampf(banner_t, 0, 1);
        rect(70, 112, 220, 24, C(4, 12, 26));
        draw_text_c(180, 116, banner, 2, (int)(255 * f), (int)(240 * f), (int)(180 * f));
    }
    (void)t;
}
static void draw_settings(void) {
    panel(48, 40, 264, 292);
    draw_text_c(180, 50, "SETTINGS", 3, 235, 250, 255);
    char buf[72];
    snprintf(buf, sizeof(buf), "VOLUME %d%%", aud_vol_pct);
    draw_text_c(180, 88, buf, 2, 200, 230, 255);
    rect(95, 112, 170, 8, C(40, 60, 100));
    rect(95, 112, 170 * aud_vol_pct / 100, 8, C(90, 220, 255));
    draw_text_c(70, 104, "-", 3, 255, 255, 255);
    draw_text_c(290, 104, "+", 3, 255, 255, 255);
    snprintf(buf, sizeof(buf), "AUDIO %s", aud_mode == 0 ? "SFX+MUSIC" : aud_mode == 1 ? "SFX" : "MUTE");
    draw_text_c(180, 134, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "BUZZER %s  BRIGHT %d%%", buzzer_on ? "ON" : "OFF", bright_pct);
    draw_text_c(180, 160, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "GAIN %s", gain_auto ? "AUTO" : "MANUAL");
    draw_text_c(180, 186, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "GAIN %.0fDB PPM %+d", gain_db, ppm_corr);
    draw_text_c(180, 212, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "RATE %.3f MSPS", sample_rate / 1e6f);
    draw_text_c(180, 238, buf, 2, 200, 230, 255);
    draw_text_c(180, 264, "LAUNCHER", 2, 255, 214, 120);
    draw_text_c(180, 290, "CLOSE", 3, 255, 224, 120);
    // dongle diag line
    draw_text_c(180, 316, dongle_info, 1, 140, 220, 190);
}
static void render(float t) {
    { uint16_t bgc=C(3,9,20); for(int i=0;i<W*H;i++) g_fb[i]=bgc; } // fast bg (perf)
    draw_spectrum_wf(t);
    if (state == ST_TITLE) {
        draw_text_c(180, 10, "SIGNAL", 4, 30, 90, 140);
        draw_text_c(180, 8, "SIGNAL", 4, 150, 240, 255);
        draw_text_c(180, 40, "HUNTER", 4, 255, 214, 110);
        // waterfall already drawn behind; title panel bottom
        panel(52, 238, 256, 104);
        char buf[64];
        snprintf(buf, sizeof(buf), "HI %d CARDS %d %s", hi_score, card_count, card_count>=24?"RANK ELITE":card_count>=12?"RANK PRO":card_count>=5?"RANK HUNTER":"RANK ROOKIE");
        draw_text_c(180, 264, buf, 1, 255, 236, 170);
        draw_text_c(180, 278, real_mode ? "DONGLE: REAL RF" : "NO DONGLE: SIM MODE", 2,
                    real_mode ? 140 : 255, real_mode ? 255 : 214, 170);
        { char bb[64]; snprintf(bb,sizeof(bb),"< %s >",bands[band_idx].name); draw_text_c(180,244,bb,2,150,240,255); }
        draw_text_c(180, 290, "TOUCH TO HUNT", 3, 255, 240, 170);
        draw_text_c(180, 322, "HOW TO      INTEL LOG", 1, 160, 210, 240);
    } else if (state == ST_HOWTO) {
        panel(40, 52, 280, 256);
        draw_text_c(180, 64, "HOW TO HUNT", 3, 235, 250, 255);
        static const char *lines[] = {
            "KNOB - TUNE FREQ", "FAST SPIN - COARSE", "TAP PEAK - JUMP THERE",
            "PILLS - DEMOD MODE", "BOTTOM L/R - BANDWIDTH", "HOLD CENTER - SCAN",
            "MATCH MODE + CENTER", "QUALITY FILLS = DECODE", "DECOYS WASTE TIME!",
            "DONGLE = REAL RF", "TOUCH TO RETURN",
        };
        for (int i = 0; i < 11; i++)
            draw_text_c(180, 100 + i * 19, lines[i], 2, 190, 230, 255);
    } else if (state == ST_LOG) {
        panel(40, 52, 280, 256);
        draw_text_c(180, 64, "INTEL LOG", 3, 235, 250, 255);
        if (card_count == 0) draw_text_c(180, 150, "NO CARDS YET", 2, 200, 220, 240);
        for (int i = log_scroll; i < card_count && i < log_scroll+9; i++) {
            char buf[64], fb[32];
            fmt_freq(fb, sizeof(fb), cards[i].freq);
            snprintf(buf, sizeof(buf), "%.11s %.9s %.20s", cards[i].call, cards[i].type, fb);
            draw_text_c(180, 100 + (i-log_scroll) * 22, buf, 2, 190, 240, 210);
        }
        draw_text_c(180, 284, "TOUCH TO RETURN", 1, 160, 210, 240);
    } else if (state == ST_CARD && last_card >= 0) {
        draw_hud(t);
        card_t *c = &cards[last_card];
        panel(58, 96, 244, 168);
        draw_text_c(180, 108, "DECODED!", 3, 140, 255, 180);
        draw_text_c(180, 140, c->call, 4, 240, 252, 255);
        char buf[64], fb[32];
        fmt_freq(fb, sizeof(fb), c->freq);
        snprintf(buf, sizeof(buf), "%s  %s", c->type, fb);
        draw_text_c(180, 176, buf, 2, 170, 225, 255);
        draw_text_c(180, 200, c->msg, 2, 255, 236, 170);
        snprintf(buf, sizeof(buf), "+%d PTS  COMBO x%d", c->pts, 1 + combo / 4 > 4 ? 4 : 1 + combo / 4);
        draw_text_c(180, 226, buf, 2, 200, 240, 210);
        draw_text_c(180, 238, c->pts>1800?"GRADE S":c->pts>1200?"GRADE A":c->pts>800?"GRADE B":"GRADE C",1,255,220,120);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 252, "TOUCH TO CONTINUE", 1, 220, 245, 255);
    } else if (state == ST_BANDCLEAR) {
        draw_hud(t);
        panel(58, 116, 244, 128);
        draw_text_c(180, 132, "BAND CLEAR!", 3, 140, 255, 180);
        char buf[48]; snprintf(buf, sizeof(buf), "SCORE %d", score);
        draw_text_c(180, 168, buf, 3, 240, 252, 255);
        snprintf(buf, sizeof(buf), "NEXT: %s", bands[band_idx + 1].name);
        draw_text_c(180, 200, buf, 2, 170, 225, 255);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 222, "TOUCH TO CONTINUE", 1, 220, 245, 255);
    } else if (state == ST_OVER) {
        draw_hud(t);
        panel(58, 116, 244, 140);
        draw_text_c(180, 132, "TIME UP", 4, 255, 140, 120);
        char buf[48]; snprintf(buf, sizeof(buf), "SCORE %d", score);
        draw_text_c(180, 172, buf, 3, 240, 252, 255);
        snprintf(buf, sizeof(buf), "HI %d  CARDS %d", hi_score, card_count);
        draw_text_c(180, 204, buf, 2, 255, 236, 170);
        if (state_t > 0.8f && ((int)(t * 1.6f) & 1))
            draw_text_c(180, 230, "TOUCH TO RETURN", 1, 220, 245, 255);
    } else {
        draw_hud(t);
    }
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        float f = clampf(p->life, 0, 1);
        add_px((int)p->x, (int)p->y, (int)(p->r * f), (int)(p->g * f), (int)(p->b * f));
        add_px((int)p->x + 1, (int)p->y, (int)(p->r * f * 0.4f), (int)(p->g * f * 0.4f), (int)(p->b * f * 0.4f));
    }
    if (!settings_open) draw_gear(296, 68);
    if (settings_open) draw_settings();
    if (t < osd_until) draw_text_c(180, 344, osd_text, 1, 255, 236, 170);
}
#ifndef SIGNAL_HOST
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
static i2c_master_dev_handle_t hap_dev;
static bool i2c_wr(i2c_master_dev_handle_t d, uint8_t reg, uint8_t v) {
    uint8_t b[2] = {reg, v};
    return d && i2c_master_transmit(d, b, 2, 50) == ESP_OK;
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
    // Shared controls own the CST816 (0x15): kc_touch_init adds the device,
    // writes FE=1/FA=0x70/EC=0x07 and installs the INT ISR. Haptics (0x5A)
    // stay on the same bus, untouched.
    kc_touch_init(bus);
    dc.device_address = 0x5A;
    if (i2c_master_probe(bus, 0x5A, 20) == ESP_OK) i2c_master_bus_add_device(bus, &dc, &hap_dev);
    printf("I2C touch=kc haptics=%p\n", hap_dev);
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
    // kc first-contact poll (INT ISR + 100ms release latch): mode pills,
    // bandwidth rim, hold-center scan, settings gear and the launcher
    // escape hatch all see the same first-contact edge.
    return kc_touch_poll(tx, ty);
}
// Encoder: shared knob_controls direction-switch decode (raw A fall=+1,
// B fall=-1). Proven mapping on this knob: A=CCW/left, B=CW/right, so
// app_main inverts raw detents: CW = +1 = frequency up (see loop).

// ---------- NVS / settings / launcher ----------
static void load_nvs(void) {
    nvs_handle_t h;
    int32_t v;
    // own namespace: hi-score, intel cards, gain/ppm/rate (+ vol/mode/buzz/
    // bright fallback if the launcher has never written shared settings)
    if (nvs_open("signalhunter", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_score = v;
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        if (nvs_get_i32(h, "gain", &v) == ESP_OK) gain_db = v / 10.0f;
        if (nvs_get_i32(h, "gauto", &v) == ESP_OK) gain_auto = v;
        if (nvs_get_i32(h, "ppm", &v) == ESP_OK) ppm_corr = v;
        if (nvs_get_i32(h, "rate", &v) == ESP_OK && v >= 0 && v < 5) { rate_idx = v; sample_rate = rate_opts[v]; }
        size_t len = sizeof(cards);
        if (nvs_get_blob(h, "cards", cards, &len) == ESP_OK) card_count = (int)(len / sizeof(card_t));
        if (card_count > MAX_CARDS) card_count = MAX_CARDS;
        nvs_close(h);
    }
    // shared knob settings (launcher namespace) override the fallback above;
    // hi-score/intel/gain/ppm/rate stay in "signalhunter", untouched here
    if (nvs_open("knob", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        nvs_close(h);
    }
    if (aud_vol_pct < 0) aud_vol_pct = 0;
    if (aud_vol_pct > 100) aud_vol_pct = 100;
    if (aud_mode < 0 || aud_mode > 2) aud_mode = 0;
    buzzer_on = buzzer_on ? 1 : 0;
    if (bright_pct < 20) bright_pct = 20;
    if (bright_pct > 100) bright_pct = 100;
    printf("NVS hi=%d cards=%d vol=%d mode=%d buzz=%d bright=%d gain=%.0f gauto=%d ppm=%+d rate=%u\n",
           hi_score, card_count, aud_vol_pct, aud_mode, buzzer_on, bright_pct,
           gain_db, gain_auto, ppm_corr, (unsigned)sample_rate);
}
static void save_settings(void) {
    nvs_handle_t h;
    if (nvs_open("signalhunter", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct); nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on); nvs_set_i32(h, "bright", bright_pct);
        nvs_set_i32(h, "gain", (int)(gain_db * 10)); nvs_set_i32(h, "gauto", gain_auto);
        nvs_set_i32(h, "ppm", ppm_corr); nvs_set_i32(h, "rate", rate_idx);
        nvs_commit(h); nvs_close(h);
    }
    // write shared settings back for the launcher/other games; "last"/"auto"
    // are the launcher's own keys and are left untouched
    if (nvs_open("knob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct); nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on); nvs_set_i32(h, "bright", bright_pct);
        nvs_commit(h); nvs_close(h);
    }
}
static void save_progress(void) {
    nvs_handle_t h;
    if (nvs_open("signalhunter", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "hi", hi_score);
    if (card_count > 0) nvs_set_blob(h, "cards", cards, card_count * sizeof(card_t));
    nvs_commit(h); nvs_close(h);
}
static void return_to_launcher(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *factory = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (factory && running && factory->address != running->address) {
        save_settings(); // persist vol/mode/buzz/bright + gain/ppm before leaving
        diag("LAUNCHER: boot factory + restart\n");
        if (esp_ota_set_boot_partition(factory) == ESP_OK) esp_restart();
        diag("LAUNCHER: set_boot_partition(factory) failed\n");
        osd("LAUNCHER BOOT FAILED", g_t);
        return;
    }
    diag("LAUNCHER: no separate factory launcher partition (safe no-op)\n");
    osd("NO LAUNCHER PARTITION", g_t);
}
// Escape hatch: finger held on the screen during power-on -> factory
// launcher. Call early in app_main, right after touch I2C is up. No-op when
// running from factory itself (standalone install), so it cannot loop.
static void launcher_escape_if_touch_held(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *factory = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (!factory || !running || factory->address == running->address) return;
    int hits = 0;
    for (int i = 0; i < 15 && hits < 2; i++) { // ~150ms sample window
        int tx, ty;
        if (touch_read(&tx, &ty)) hits++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (hits >= 2) {
        printf("LAUNCHER ESCAPE: touch held at boot -> boot factory + restart\n");
        if (esp_ota_set_boot_partition(factory) == ESP_OK) esp_restart();
    }
}
// ---------- esp-rtl-sdr integration (real RF) ----------
static esp_rtl_sdr_handle_t sdr;
static volatile int sdr_ready_evt, sdr_gone_evt, sdr_retune_req, sdr_apply_req, sdr_streaming;
static void sdr_event_cb(esp_rtl_sdr_event_t event, const void *payload, void *ctx) {
    (void)ctx;
    switch (event) {
    case ESP_RTL_SDR_EVT_ENUMERATED: case ESP_RTL_SDR_EVT_READY:
        dongle_present = 1; sdr_ready_evt = 1; break;
    case ESP_RTL_SDR_EVT_DISCONNECTED:
        dongle_present = 0; sdr_gone_evt = 1; break;
    case ESP_RTL_SDR_EVT_IQ_BLOCK: {
        const esp_rtl_sdr_iq_block_t *blk = (const esp_rtl_sdr_iq_block_t *)payload;
        if (blk && blk->data) iq_push(blk->data, blk->bytes);
        break; }
    case ESP_RTL_SDR_EVT_ERROR:
        diag("SDR ERROR event\n"); break;
    default: break;
    }
}
static void sdr_request_retune(void) { sdr_retune_req = 1; }
static void sdr_apply_settings(void) { sdr_apply_req = 1; save_settings(); }
static void sdr_poll(void) { // main loop context: start/stop/retune legal here
    if (!sdr) return;
    if (sdr_gone_evt) {
        sdr_gone_evt = 0; real_mode = 0; sdr_streaming = 0;
        snprintf(dongle_info, sizeof(dongle_info), "NO DONGLE - SIM");
        osd("DONGLE REMOVED - SIM MODE", g_t);
        diag("SDR disconnected -> SIM\n");
        esp_rtl_sdr_stop(sdr, 200);
    }
    if (sdr_ready_evt && !sdr_streaming) {
        sdr_ready_evt = 0;
        esp_rtl_sdr_device_info_t info;
        if (esp_rtl_sdr_get_device_info(sdr, &info) == ESP_OK && info.present) {
            snprintf(dongle_info, sizeof(dongle_info), "%04X:%04X %s %s",
                     info.vid, info.pid, esp_rtl_sdr_profile_to_name(esp_rtl_sdr_get_profile(sdr)),
                     info.high_speed ? "HS" : "FS");
        }
        esp_err_t err = esp_rtl_sdr_start_hz(sdr, (uint32_t)center_hz, sample_rate);
        if (err == ESP_OK) {
            sdr_streaming = 1; real_mode = 1;
            esp_rtl_sdr_set_freq_correction(sdr, ppm_corr);
            if (gain_auto) esp_rtl_sdr_set_tuner_gain_mode(sdr, 0);
            else { esp_rtl_sdr_set_tuner_gain_mode(sdr, 1); esp_rtl_sdr_set_tuner_gain(sdr, (int)(gain_db * 10)); }
            osd("DONGLE: REAL RF", g_t);
            char buf[96]; snprintf(buf, sizeof(buf), "SDR REAL %s rate=%u\n", dongle_info, (unsigned)sample_rate);
            diag(buf);
        } else {
            char buf[80]; snprintf(buf, sizeof(buf), "SDR start failed %s -> SIM\n", esp_rtl_sdr_err_to_name(err));
            diag(buf); osd("DONGLE START FAILED - SIM", g_t);
        }
    }
    if (sdr_streaming && sdr_retune_req) {
        sdr_retune_req = 0;
        // retune LO only when window center moved materially
        static double last_lo;
        if (fabs(center_hz - last_lo) > sample_rate * 0.05) {
            last_lo = center_hz;
            esp_rtl_sdr_retune_hz(sdr, (uint32_t)center_hz);
        }
    }
    if (sdr_apply_req) {
        sdr_apply_req = 0;
        if (sdr_streaming) {
            esp_rtl_sdr_set_freq_correction(sdr, ppm_corr);
            if (gain_auto) esp_rtl_sdr_set_tuner_gain_mode(sdr, 0);
            else { esp_rtl_sdr_set_tuner_gain_mode(sdr, 1); esp_rtl_sdr_set_tuner_gain(sdr, (int)(gain_db * 10)); }
            uint32_t cur_rate = 0;
            esp_rtl_sdr_get_sample_rate(sdr, &cur_rate);
            if (cur_rate != sample_rate) {
                esp_rtl_sdr_stop(sdr, 500); sdr_streaming = 0; real_mode = 0;
                sdr_ready_evt = 1; // restart with new rate via poll
            }
        }
    }
}
static void sdr_init(void) {
    esp_rtl_sdr_config_t cfg;
    esp_rtl_sdr_config_default(&cfg);
    cfg.delivery_mode = ESP_RTL_SDR_DELIVERY_CALLBACK;
    cfg.event_cb = sdr_event_cb;
    cfg.usb_task_core_id = 1;      // USB owner on core1 with DSP/audio
    cfg.transfer_bytes = 16384;
    cfg.transfer_count = 6;
    esp_err_t err = esp_rtl_sdr_install(&cfg, &sdr);
    char buf[96];
    snprintf(buf, sizeof(buf), "SDR install %s driver=%s (SIM until dongle)\n",
             esp_rtl_sdr_err_to_name(err), esp_rtl_sdr_get_version_string());
    diag(buf);
    if (err != ESP_OK) sdr = NULL;
}
// audio+DSP task core1: jack I2S1 48k APLL slot32, XSMT after start
static bool aud_ok;
static void audio_task(void *arg) {
    (void)arg;
    gpio_config_t xm = {.pin_bit_mask = 1ULL << XSMT_PIN, .mode = GPIO_MODE_INPUT_OUTPUT};
    gpio_config(&xm); gpio_set_level(XSMT_PIN, 0);
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(1, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 8; chan_cfg.dma_frame_num = 256;
    i2s_chan_handle_t tx = NULL;
    if (i2s_new_channel(&chan_cfg, &tx, NULL) != ESP_OK) { printf("AUDIO channel FAILED\n"); vTaskDelete(NULL); return; }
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
    if (i2s_channel_init_std_mode(tx, &std_cfg) != ESP_OK || i2s_channel_enable(tx) != ESP_OK) {
        printf("AUDIO i2s init FAILED\n"); vTaskDelete(NULL); return;
    }
    static int16_t buf[512 * 2]; static float mono[256];
    memset(buf, 0, sizeof(buf));
    size_t w = 0;
    for (int i = 0; i < 6; i++) i2s_channel_write(tx, buf, sizeof(buf), &w, portMAX_DELAY);
    gpio_set_level(XSMT_PIN, 1);
    audio_engine_init(); aud_ok = true;
    printf("AUDIO jack I2S1 48K APLL slot32 XSMT=%d mode=%d vol=%d\n",
           gpio_get_level(XSMT_PIN), aud_mode, aud_vol_pct);
    static const int bf[] = {660, 990, 1320}, bm[] = {60, 60, 120};
    buzz_seq(bf, bm, 3);
    int fft_div = 0;
    while (1) {
        int64_t t0 = esp_timer_get_time();
        if (real_mode) {
            dsp_drain();
            if (++fft_div >= 3) { fft_div = 0; dsp_fft_from_ring(); } // ~31Hz waterfall FFT
        }
        audio_render(mono, 256);
        if (esp_timer_get_time() - t0 > 10000) aud_underruns++;
        float peak = 0;
        for (int i = 0; i < 256; i++) {
            float a = fabsf(mono[i]); if (a > peak) peak = a;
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
    printf("\n=== SIGNAL HUNTER knob SDR game ===\n");
    printf("Controls: knob=tune, tap peak=jump, pills=mode, bottom=BW, hold center=scan, gear=settings\n");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }
    load_nvs();
    trans_done = xSemaphoreCreateBinary(); xSemaphoreGive(trans_done);
    fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    bg_fb = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    iq_ring = heap_caps_malloc(IQ_RING, MALLOC_CAP_SPIRAM);
    if (!fb[0]) fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    if (!fb[1]) fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    printf("Framebuffers %p %p bg %p iq %p heap_psram_free=%u heap_int_free=%u\n",
           fb[0], fb[1], bg_fb, iq_ring,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    turbo_init(); bg_prerender();
    lcd_init(); buzzer_init(); i2c_init();
    launcher_escape_if_touch_held(); // held touch at power-on -> launcher
    kc_encoder_init();
    xTaskCreatePinnedToCore(audio_task, "audio_dsp", 16384, NULL, 5, NULL, 1);
    sdr_init();
    band_idx = 0; gen_band(0, 0); state = ST_TITLE;
    osd("NO DONGLE - SIM MODE", 0);
    printf("TITLE attract hi=%d cards=%d\n", hi_score, card_count);
    // Title reached = healthy: cancel OTA rollback so power-cycling in-game
    // stays in-game instead of returning to the launcher.
    printf("OTA mark-valid %s\n",
           esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));
    int cur = 0, frames = 0, was_touching = 0;
    int64_t stat_us = esp_timer_get_time();
    double frame_ms_sum = 0, frame_ms_max = 0;
    uint32_t last_iq_bytes = 0;
    while (1) {
        int64_t frame_start = esp_timer_get_time();
        float dt = 1.0f / 60.0f; g_t += dt;
        uint32_t now_ms = (uint32_t)(frame_start / 1000);
        float kc_velocity = 0;
        // Sign mapping: module raw A fall=+1 / B fall=-1; on this knob
        // A=CCW/left, B=CW/right (existing proven decode), so invert:
        // CW (B) = +detent = frequency up, CCW (A) = -detent = down.
        int detents = -kc_encoder_poll(&kc_velocity);
        (void)now_ms;
        int tx = -1, ty = -1;
        int touching = touch_read(&tx, &ty) ? 1 : 0;
        int touch_edge = touching && !was_touching; was_touching = touching;
        sdr_poll();
        handle_input(detents, -kc_velocity, touching, tx, ty, touch_edge, dt);
        buzzer_update(17);
        if (!settings_open) game_update(dt);
        g_fb = fb[cur];
        render(g_t);
        xSemaphoreTake(trans_done, portMAX_DELAY);
        lcd_push_async(fb[cur]); cur ^= 1;
        int64_t elapsed = esp_timer_get_time() - frame_start;
        double ms = elapsed / 1000.0;
        frame_ms_sum += ms; if (ms > frame_ms_max) frame_ms_max = ms; frames++;
        if (frame_start - stat_us >= 1000000) {
            uint32_t iq_now = iq_bytes_total;
            eff_sps = (iq_now - last_iq_bytes) / 2.0f; last_iq_bytes = iq_now;
            esp_rtl_sdr_metrics_t met; uint32_t overruns = 0;
            if (sdr && esp_rtl_sdr_get_metrics(sdr, &met) == ESP_OK) overruns = met.overruns;
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f state=%d band=%d score=%d signals=%d parts=%d real=%d eff_sps=%.0f iq_drops=%u overruns=%u audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max, state, band_idx, score,
                   count_signals(), count_parts(), real_mode, eff_sps, (unsigned)iq_drops,
                   (unsigned)overruns, aud_ok, aud_underruns, aud_peak_milli / 1000.0f,
                   aud_wr_fail, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            aud_peak_milli = 0; frames = 0; frame_ms_sum = 0; frame_ms_max = 0;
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
    g_fb = malloc(W * H * 2); bg_fb = malloc(W * H * 2);
    iq_ring = malloc(IQ_RING);
    turbo_init(); bg_prerender(); audio_engine_init();
    hi_score = 12400;
    float dt = 1.0f / 60.0f;
    // FFT self-test: tone at +0.25*rate -> bin 768 -> shifted bin index 128 in spec_bins
    for (int n = 0; n < FFT_N; n++) {
        float ph = TAU_F * 0.25f * n;
        iq_ring[n * 2] = (uint8_t)(127.5f + 100 * cosf(ph));
        iq_ring[n * 2 + 1] = (uint8_t)(127.5f + 100 * sinf(ph));
    }
    iq_head = FFT_N * 2; iq_tail = 0;
    dsp_fft_from_ring();
    int peak_bin = 0; float peak_v = 0;
    for (int i = 0; i < BINS; i++) if (spec_bins[i] > peak_v) { peak_v = spec_bins[i]; peak_bin = i; }
    printf("FFT test: peak_bin=%d (expect ~128) peak=%.2f %s\n", peak_bin, peak_v,
           (peak_bin > 122 && peak_bin < 134) ? "PASS" : "FAIL");
    iq_head = iq_tail = 0;
    // title attract 4s
    band_idx = 0; gen_band(0, 0); state = ST_TITLE;
    for (int i = 0; i < 240; i++) { g_t += dt; game_update(dt); }
    render(g_t); write_ppm("signal-hunter-title.ppm");
    // gameplay: FM band, tuned onto strongest FM signal, WFM, decode filling
    start_run();
    int best = -1; float bs = 0;
    for (int i = 0; i < MAX_SIG; i++)
        if (sigs[i].alive && !sigs[i].decoy && sigs[i].strength > bs) { bs = sigs[i].strength; best = i; }
    tune_hz = sigs[best].freq + 15000; center_hz = tune_hz;
    cur_mode = sigs[best].need_mode; cur_bw = sigs[best].bw;
    score = 3200; combo = 2;
    for (int i = 0; i < 110; i++) { g_t += dt; game_update(dt); if (state == ST_CARD) state = ST_PLAY; }
    decode_prog = 0.68f; time_left = 96;
    render(g_t); write_ppm("signal-hunter-gameplay.ppm");
    printf("gameplay lock=%d quality=%.2f snr=%.1f found=%d/%d\n", lock_idx, quality, snr_db, found, need_found);
    // decode card
    complete_decode(best);
    for (int i = 0; i < 30; i++) { g_t += dt; game_update(dt); }
    render(g_t); write_ppm("signal-hunter-card.ppm");
    // render bench
    state = ST_PLAY;
    extern long clock(void);
    long c0 = clock();
    for (int i = 0; i < 600; i++) { g_t += dt; game_update(dt); render(g_t); }
    long c1 = clock();
    printf("host update+render bench avg=%.3f ms/frame (x86, not device) parts=%d\n",
           (double)(c1 - c0) * 1000.0 / 1000000.0 / 600, count_parts());
    // audio sanity: CW off-center + FM
    static float abuf[24000];
    dm_type = SIG_CW; dm_snr = 0.9f; dm_strength = 0.9f; dm_mode_ok = 1; dm_offset = 0.4f; dm_key = 1;
    audio_render(abuf, 24000);
    float peak = 0, rms = 0;
    for (int i = 0; i < 24000; i++) { float a = fabsf(abuf[i]); if (a > peak) peak = a; rms += abuf[i] * abuf[i]; }
    printf("audio CW 1s peak=%.3f rms=%.3f\n", peak, sqrtf(rms / 24000));
    // demod pipeline test: synthetic FM-ish IQ through channelizer
    sample_rate = 960000; cur_mode = MODE_WFM; dsp_offset_hz = 0; real_mode = 1;
    static uint8_t iqbuf[96000 * 2];
    double ph = 0;
    for (int n = 0; n < 96000; n++) {
        double f = 75000.0 * sin(TAU_F * 1000.0 * n / 960000.0);
        ph += TAU_F * f / 960000.0;
        iqbuf[n * 2] = (uint8_t)(127.5 + 90 * cos(ph));
        iqbuf[n * 2 + 1] = (uint8_t)(127.5 + 90 * sin(ph));
    }
    dsp_iq_block(iqbuf, 96000);
    int got = 0; float dpeak = 0;
    int ok; float v;
    while ((v = ra_pop(&ok), ok)) { got++; if (fabsf(v) > dpeak) dpeak = fabsf(v); }
    printf("demod WFM test: %d audio samples (expect ~2400) peak=%.3f %s\n",
           got, dpeak, (got > 2000 && got < 2800 && dpeak > 0.05f) ? "PASS" : "FAIL");
    real_mode = 0;
    return 0;
}
#endif

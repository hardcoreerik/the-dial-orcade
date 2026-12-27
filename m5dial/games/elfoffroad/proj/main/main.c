// ===== M5Dial port (Dial Orcade games A) =====
// ESP32-S3FN8 8MB, NO PSRAM, GC9A01 240x240. Game logic/rendering stays in
// 360x360 virtual coords; px/add_px/blend_px/span scale 2/3 into the single
// 240x240 internal-DMA framebuffer (fb[1] aliases fb[0]; m5_lcd_push is
// synchronous). Platform via components/m5dial_hal (m5_* + kc_* API, touch
// 360-virtual). Haptics: no-op (no motor). NVS namespaces prefixed m5_.
// Button-held or touch-held at boot escapes to factory launcher; settings
// LAUNCHER preserved; OTA mark-valid at title preserved.
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
// ElfOffRoad Knob — driving slice (Guition JC3636F118C, ESP32-S31)
// Segment-based pseudo-3D trail racer. Own code; pinout/ST77916 init data
// from Guition board definition (read as data only). M0 bench measured:
// QSPI 80MHz full-frame push 8ms, touch 0x15, haptics 0x5A, no IMU.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#ifndef ELF_HOST
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "knob_controls.h" // M5Dial HAL: quadrature A41/B40, FT3267 touch 360-virtual
#include "m5dial_hal.h"
#else
#include <stdint.h>
#include <stdbool.h>
typedef void *SemaphoreHandle_t;
#define MALLOC_CAP_INTERNAL 0
#define MALLOC_CAP_DMA 0
#define heap_caps_malloc(sz, cap) malloc(sz)
#endif // shared encoder/touch (GPIO7/6/8)

// (Guition pins removed: M5Dial via m5dial_hal)

static int bright_pct = 100; // backlight %, NVS
#define W 360
#define H 360
#define FBW 240
#define FBH 240


static SemaphoreHandle_t trans_done;
static uint16_t *fb[2];


static inline uint16_t swap16(uint16_t v) { return (v >> 8) | (v << 8); }
static inline uint16_t C(int r, int g, int b) {
    // M5Dial native-240 grade: +25% saturation, +6% contrast (GC9A01).
    // Art was authored for the 360 knob panel and downscaled 2/3; the
    // grade restores punch lost to downscale + 565 quantisation.
    int avg = (r + g + b) / 3;
    r = avg + (r - avg) * 5 / 4;
    g = avg + (g - avg) * 5 / 4;
    b = avg + (b - avg) * 5 / 4;
    r = 128 + (r - 128) * 17 / 16;
    g = 128 + (g - 128) * 17 / 16;
    b = 128 + (b - 128) * 17 / 16;
    if (r > 255) r = 255;
    if (g > 255) g = 255;
    if (b > 255) b = 255;
    if (r < 0) r = 0;
    if (g < 0) g = 0;
    if (b < 0) b = 0;
    return swap16((uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)));
}

static void lcd_push_async(uint16_t *buf) {
#ifndef ELF_HOST
    m5_lcd_push(buf); // synchronous GC9A01 push of the 240x240 fb
    if (trans_done) xSemaphoreGive(trans_done);
#else
    (void)buf;
#endif
}
static void lcd_init(void) {
#ifndef ELF_HOST
    m5_power_hold();
    m5_lcd_init_pct(bright_pct);
    printf("LCD GC9A01 240x240 via m5dial_hal init OK\n");
#endif
}

// ---------- drawing primitives (into g_fb) ----------
static uint16_t *g_fb;
static inline void px(int x, int y, uint16_t c) {
    if ((unsigned)x < W && (unsigned)y < H) g_fb[(y * 2 / 3) * FBW + (x * 2 / 3)] = c;
}
static void span(int y, int x0, int x1, uint16_t c) {
    if (y < 0 || y >= H) return;
    if (x0 < 0) x0 = 0;
    if (x1 >= W) x1 = W - 1;
    y = y * 2 / 3; x0 = x0 * 2 / 3; x1 = x1 * 2 / 3; if (x1 < x0) x1 = x0;
    uint16_t *row = &g_fb[y * FBW];
    for (int x = x0; x <= x1; x++) row[x] = c;
}
static void rect(int x, int y, int w, int h, uint16_t c) {
    for (int j = y; j < y + h; j++) span(j, x, x + w - 1, c);
}
static void ellipse(int cx, int cy, int rx, int ry, uint16_t c) {
    if (rx <= 0 || ry <= 0) return;
    for (int j = -ry; j <= ry; j++) {
        float t = 1.0f - (float)(j * j) / (float)(ry * ry);
        int dx = (int)(rx * sqrtf(t > 0 ? t : 0));
        span(cy + j, cx - dx, cx + dx, c);
    }
}
static void tri(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c) {
    // sort by y
    if (y0 > y1) { int tx=x0,ty=y0; x0=x1;y0=y1;x1=tx;y1=ty; }
    if (y1 > y2) { int tx=x1,ty=y1; x1=x2;y1=y2;x2=tx;y2=ty; }
    if (y0 > y1) { int tx=x0,ty=y0; x0=x1;y0=y1;x1=tx;y1=ty; }
    if (y2 == y0) return;
    for (int y = y0; y <= y2; y++) {
        float t = (float)(y - y0) / (float)(y2 - y0);
        int xa = x0 + (int)((x2 - x0) * t);
        int xb;
        if (y < y1) {
            float t2 = y1 == y0 ? 0 : (float)(y - y0) / (float)(y1 - y0);
            xb = x0 + (int)((x1 - x0) * t2);
        } else {
            float t2 = y2 == y1 ? 0 : (float)(y - y1) / (float)(y2 - y1);
            xb = x1 + (int)((x2 - x1) * t2);
        }
        if (xa > xb) { int tmp = xa; xa = xb; xb = tmp; }
        span(y, xa, xb, c);
    }
}
// trapezoid between (cx1,w1,y1) near/bottom and (cx2,w2,y2) far/top; y2<=y1
static void trap(int cx1, int w1, int y1, int cx2, int w2, int y2, uint16_t c) {
    if (y1 < y2) return;
    if (y2 < 0) { // clip top
        float t = (float)(0 - y2) / (float)(y1 - y2 + 1);
        cx2 = cx2 + (int)((cx1 - cx2) * t);
        w2 = w2 + (int)((w1 - w2) * t);
        y2 = 0;
    }
    if (y1 >= H) y1 = H - 1;
    int dy = y1 - y2;
    for (int y = y2; y <= y1; y++) {
        float t = dy ? (float)(y - y2) / (float)dy : 1.0f;
        int cx = cx2 + (int)((cx1 - cx2) * t);
        int w = w2 + (int)((w1 - w2) * t);
        span(y, cx - w, cx + w, c);
    }
}
static void thick_line(int x0, int y0, int x1, int y1, int thick, uint16_t c) {
    int steps = abs(x1 - x0) > abs(y1 - y0) ? abs(x1 - x0) : abs(y1 - y0);
    if (steps == 0) steps = 1;
    for (int i = 0; i <= steps; i++) {
        int x = x0 + (x1 - x0) * i / steps;
        int y = y0 + (y1 - y0) * i / steps;
        ellipse(x, y, thick, thick, c);
    }
}
static void arc(int cx, int cy, int r, float a0, float a1, int thick, uint16_t c) {
    int steps = (int)(fabsf(a1 - a0) * r / 3.0f) + 1;
    for (int i = 0; i <= steps; i++) {
        float a = a0 + (a1 - a0) * i / steps;
        ellipse(cx + (int)(r * cosf(a)), cy + (int)(r * sinf(a)), thick, thick, c);
    }
}

// ---------- tiny 5x7 font ----------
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
 {'K',{"#   #","#  # ","# #  ","##   ","# #  ","#  # ","#   #"}},
 {'L',{"#    ","#    ","#    ","#    ","#    ","#    ","#####"}},
 {'M',{"#   #","## ##","# # #","# # #","#   #","#   #","#   #"}},
 {'N',{"#   #","##  #","# # #","#  ##","#   #","#   #","#   #"}},
 {'O',{" ### ","#   #","#   #","#   #","#   #","#   #"," ### "}},
 {'P',{"#### ","#   #","#   #","#### ","#    ","#    ","#    "}},
 {'R',{"#### ","#   #","#   #","#### ","# #  ","#  # ","#   #"}},
 {'S',{" ####","#    ","#    "," ### ","    #","    #","#### "}},
 {'T',{"#####","  #  ","  #  ","  #  ","  #  ","  #  ","  #  "}},
 {'U',{"#   #","#   #","#   #","#   #","#   #","#   #"," ### "}},
 {'V',{"#   #","#   #","#   #","#   #","#   #"," # # ","  #  "}},
 {'W',{"#   #","#   #","#   #","# # #","# # #","## ##","#   #"}},
 {'Y',{"#   #","#   #"," # # ","  #  ","  #  ","  #  ","  #  "}},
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
 {' ',{"     ","     ","     ","     ","     ","     ","     "}},
};
static const glyph_t *glyph_for(char ch) {
    if (ch >= 'a' && ch <= 'z') ch -= 32;
    for (size_t i = 0; i < sizeof(font) / sizeof(font[0]); i++)
        if (font[i].ch == ch) return &font[i];
    return &font[sizeof(font) / sizeof(font[0]) - 1];
}
static int text_w(const char *s, int scale) { return (int)strlen(s) * 6 * scale - scale; }
static void draw_text(int x, int y, const char *s, int scale, uint16_t c) {
    for (; *s; s++) {
        const glyph_t *g = glyph_for(*s);
        for (int r = 0; r < 7; r++)
            for (int col = 0; col < 5; col++)
                if (g->rows[r][col] == '#')
                    rect(x + col * scale, y + r * scale, scale, scale, c);
        x += 6 * scale;
    }
}
static void draw_text_c(int cx, int y, const char *s, int scale, uint16_t c) {
    int x = cx - text_w(s, scale) / 2;
    draw_text(x + scale, y + scale, s, scale, C(10, 20, 10)); // shadow
    draw_text(x, y, s, scale, c);
}

// ---------- I2C: touch + haptics ----------

static void i2c_init(void) {
#ifndef ELF_HOST
    kc_touch_init(m5_i2c_init()); // FT3267 @0x38, 360-virtual coords
    printf("I2C touch via m5dial_hal/kc (haptics: none on M5Dial)\n");
#endif
}
static void haptic(uint8_t effect, int min_gap_ms) { (void)effect; (void)min_gap_ms; } // no haptic motor on M5Dial
// returns true if touching, fills coords. Shared module: first-contact
// immediate (INT-timestamped, no missed between-frame taps) + 100ms
// release latch, so brake/boost/settings/gear rim zones (geometry below,
// unchanged) react on first contact and hold through INT gaps.
static bool touch_read(int *tx, int *ty) {
#ifndef ELF_HOST
    return kc_touch_poll(tx, ty);
#else
    (void)tx; (void)ty; return false;
#endif
}

// ---------- encoder: shared knob_controls module ----------
// Measured truth (2026-12-25 capture): direction-switch, NOT quadrature.
// A=GPIO7 pulses alone one way, B=GPIO6 alone the other; module emits
// A fall=+1, B fall=-1 with 1.5ms stable debounce / 6ms refractory /
// 3ms opposite blanking, counting every detent at fast spin.
// Sign: old dual-model raw gave A-first=+1 and ENC_DIR_SIGN=-1 delivered
// A-first as -1 (left), which Erik verified as right=right 2026-12-24.
// An A-only pulse is that same A-first physical direction, so applying
// the same -1 to the module output keeps A pulse=left, B pulse=right.
// Steering gain/decay downstream unchanged (0.17/detent, exp decay);
// kc_encoder_poll returns the full signed count since last frame.
#define ENC_DIR_SIGN (1) // M5Dial HAL kc: CW positive
static int32_t detent_total;
static int encoder_poll(uint32_t now_ms) {
    (void)now_ms;
#ifdef ELF_HOST
    return 0;
#else
    float vel = 0;
    int d = ENC_DIR_SIGN * kc_encoder_poll(&vel);
    if (d) {
        detent_total += d;
        printf("ENC_DETENT dir=%+d total=%ld vel=%.1f via kc\n",
               d, (long)detent_total, (double)(ENC_DIR_SIGN * vel));
    }
    return d;
#endif
}
static void encoder_init(void) {
#ifndef ELF_HOST
    kc_encoder_init();
#endif
}

// ---------- audio: TSO-style music + SFX synth (PCM5100A -> 3.5mm jack) ----------
// F118 has NO speaker/PA: jack (line level) + GPIO44 buzzer are the outputs.
// Code-sequenced 8-voice chiptune of the original ElfOffRoad theme
// (D minor, Dm-Bb-F-C-Dm-Bb-Gm-A; see SOUND-SPEC.md) + procedural SFX.
// 24000 Hz mono synth, 2x upsampled to 48kHz stereo I2S1 (vendor board config). No samples.
// Tuning knobs (one-constant changes):
#define AUD_MASTER_VOL   0.85f   // piezo: headroom, no solid buzz   // master ceiling into soft clip
#define AUD_MUSIC_VOL    0.62f   // piezo single voice: melody first   // music bus
#define AUD_ENGINE_VOL   0.14f   // piezo: engine is a gated putter, not a drone   // engine bus (pitch carries it)
#define AUD_SFX_VOL      1.00f   // SFX bus
#define AUD_BELLS_VOL    0.60f   // sleigh-bell arp layer
#define AUD_TITLE_BPM    142.0f
#define AUD_RACE_BPM     168.0f

// shared with game loop (written by render core, read by audio core)
static volatile float aud_speed_pct;    // 0..1
static volatile int aud_state;          // 0 title, 1 countdown, 2 racing, 3 finish
static volatile int aud_thud;           // set 1 = collision
static volatile int aud_ev_collect;     // counter, pinecone collected
static volatile int aud_beep_seq;       // counter, countdown beep (aud_beep_go: 0=660,1=990)
static volatile int aud_beep_go;
static volatile int aud_tick;           // counter, menu detent tick
static volatile int aud_boosting, aud_offroad, aud_braking;
static volatile int aud_mode;           // 0 music+SFX, 1 SFX only, 2 mute (NVS)
static volatile int aud_vol_pct = 100;   // user volume 0..100 (NVS)
static volatile int aud_settings_open;  // duck music while settings panel up
static volatile int aud_cfg = 1;        // legacy test-cfg (NVS); jack config is fixed now
static volatile int buzzer_on = 1;      // buzzer SFX toggle (NVS), default ON
// (Bluetooth A2DP stripped: ESP32-S3 has no classic BT; music -> buzzer PWM)
static volatile int aud_test_req;       // counter: UI requests config cycle+test
static volatile int aud_test_result;    // 0 none, 1 ok, -1 fail (audio task -> UI)
static volatile int aud_test_result_cfg;
static volatile int aud_underruns;
static volatile int aud_peak_milli;   // peak |mix| x1000 since last STATS
static volatile int aud_wr_fail;      // i2s write short/error count
static volatile int aud_music_bar;
static bool aud_ok;
static float aud_osd_until = -1.0f;
static const char *aud_osd_text = "";
static const char *aud_osd_sub = "";    // second OSD line (audio test desc)
static char aud_osd_buf[24];

// AUDIO_ENGINE_BEGIN (host-testable: no IDF calls inside)
#define AUD_SR 24000.0f
static float mfreq[128];
static uint32_t aud_rng = 22222u;
static inline float aud_noise(void) {
    aud_rng = aud_rng * 1664525u + 1013904223u;
    return ((int32_t)(aud_rng >> 9) & 0xFFFF) / 32768.0f - 1.0f;
}
static inline float soft_clip(float x) { return x / (1.0f + fabsf(x)); }
static inline float osc_saw(float ph) { return 2.0f * ph - 1.0f; }
static inline float osc_tri(float ph) { return ph < 0.5f ? ph * 4 - 1 : 3 - ph * 4; }
static inline void ph_adv(float *ph, float fr) {
    *ph += fr / AUD_SR;
    if (*ph >= 1.0f) *ph -= (int)*ph;
}

typedef struct { float ph, fr, env, dec, lp; } voice_t;
static voice_t v_str1, v_str2, v_arp, v_gtr, v_gtr5, v_lead, v_pad1, v_pad2, v_bass;
static float lead_vib_ph;
static int lead_midi_cur;
// drums
static float d_kick_env, d_kick_ph, d_snare_env, d_hat_env, d_crash_env;
static float d_timp_env, d_timp_ph, d_timp_fr, d_noise_lp;
// engine + continuous SFX
static float eng_ph, eng_fr = 80.0f, eng_lp, eng_put_ph;
static float whoosh_lp, whoosh_gain, skid_lp1, skid_lp2, skid_gain, skid_am_ph;
static float rumble_lp, rumble_gain, rumble_am_ph, rumble_knock_ph;
static float boost_glide_t = 1e9f, boost_glide_ph, boost_glide_lp;
// one-shot SFX
static float sfx_collect_env, sfx_collect_ph; static int sfx_collect_idx, sfx_collect_timer;
static float sfx_bell_freqs[4]; static int sfx_bell_mode;
static float sfx_beep_env, sfx_beep_ph, sfx_beep_fr; static int sfx_beep_left;
static float sfx_thud_env, sfx_thud_ph, sfx_thud_lp;
static float sfx_tick_env, sfx_tick_ph;
static int seen_collect, seen_beep, seen_tick, prev_boosting;
static float duck_env, master_ramp;
// sequencer
enum { MUS_OFF, MUS_TITLE, MUS_RACE, MUS_FANFARE };
static int mus_mode = MUS_TITLE, mus_bar, mus_step;
static float mus_step_acc, mus_samples_per_step;
static int fanfare_t;               // samples since fanfare start
static int fanfare_hit;             // next hit index
static const int8_t prog_root[8]  = {38, 46, 41, 36, 38, 46, 43, 45}; // Dm Bb F C Dm Bb Gm A
static const int8_t prog_third[8] = { 3,  4,  4,  4,  3,  4,  3,  4};
static const int8_t ost_pat[16]   = {0,1,2,1, 0,2,1,2, 0,1,2,1, 3,2,1,2};
static const int8_t arp_pat[8]    = {2,1,0,1, 2,1,3,1};
// heroic lead, 64 16th-steps (0 = sustain): A D F E | D. C Bb A | Bb D F G | A. G F E
static const int8_t lead_seq[64] = {
    69,0,0,0, 74,0,0,0, 77,0,0,0, 76,0,0,0,
    74,0,0,0, 0,0,72,0, 70,0,0,0, 69,0,0,0,
    70,0,0,0, 74,0,0,0, 77,0,0,0, 79,0,0,0,
    81,0,0,0, 0,0,79,0, 77,0,0,0, 76,0,0,0,
};

static void note_on(voice_t *v, int midi, float env, float dec_tau_s) {
    if (midi < 0) midi = 0;
    if (midi > 127) midi = 127;
    v->fr = mfreq[midi];
    v->env = env;
    v->dec = expf(-1.0f / (dec_tau_s * AUD_SR));
}
static int chord_tone(int bar, int idx, int octave) { // idx 0 root 1 third 2 fifth 3 root+8ve
    int b = bar & 7;
    int off = idx == 0 ? 0 : idx == 1 ? prog_third[b] : idx == 2 ? 7 : 12;
    return prog_root[b] + octave + off;
}
static void trig_kick(void)  { d_kick_env = 1.0f; d_kick_ph = 0; }
static void trig_snare(void) { d_snare_env = 1.0f; }
static void trig_hat(float g){ if (g > d_hat_env) d_hat_env = g; }
static void trig_crash(void) { d_crash_env = 1.0f; }
static void trig_timp(int midi) { d_timp_env = 1.0f; d_timp_ph = 0; d_timp_fr = mfreq[midi] * 2.0f; }
static void trig_bells(const float *freqs) {
    for (int i = 0; i < 4; i++) sfx_bell_freqs[i] = freqs[i];
    sfx_bell_mode = 1; sfx_collect_idx = 0; sfx_collect_timer = 0; sfx_collect_env = 0;
}
static void trig_collect(void) {
    static const float f[4] = {1319, 1568, 1976, 2637}; // E6 G6 B6 E7 sparkle
    trig_bells(f); sfx_bell_mode = 0;
    duck_env = 1.0f;
}
static void trig_beep(int go) {
    sfx_beep_fr = go ? 990.0f : 660.0f;
    sfx_beep_env = 1.0f; sfx_beep_left = (int)(0.28f * AUD_SR); sfx_beep_ph = 0;
    duck_env = 1.0f;
}
static void trig_thud(void) { sfx_thud_env = 1.0f; sfx_thud_ph = 0; duck_env = 1.0f; }
static void trig_tick(void) { sfx_tick_env = 1.0f; sfx_tick_ph = 0; }
static void trig_stab(int bar, float dec_tau) { // guitar power + pad + bass + timpani hit
    note_on(&v_gtr,  chord_tone(bar, 0, 12), 0.85f, dec_tau);
    note_on(&v_gtr5, chord_tone(bar, 2, 12), 0.60f, dec_tau);
    note_on(&v_pad1, chord_tone(bar, 0, 12), 0.50f, dec_tau * 1.6f);
    note_on(&v_pad2, chord_tone(bar, 1, 12), 0.42f, dec_tau * 1.6f);
    note_on(&v_bass, prog_root[bar & 7],     0.90f, dec_tau);
    trig_timp(prog_root[bar & 7]);
}

static void mus_trigger_step(void) {
    int bar = mus_bar, step = mus_step;
    int race = (mus_mode == MUS_RACE);
    // arrangement layers
    int drums, guitar, bass_on, pad_on, lead_on, strings_on = 1;
    float str_gain = 0.34f;
    if (race) {
        drums = guitar = bass_on = lead_on = 1; pad_on = 0;
    } else { // title 16 bars
        drums    = (bar >= 4 && bar <= 11) || bar == 15;
        guitar   = (bar >= 4 && bar <= 11);
        bass_on  = (bar >= 4 && bar <= 11) || bar == 15;
        pad_on   = (bar >= 8 && bar <= 13);
        lead_on  = (bar >= 8 && bar <= 11);
        if (bar >= 12 && bar <= 13) str_gain = 0.16f;      // breakdown
        if (bar == 14) {                                    // dramatic stop hits
            strings_on = 0;
            if (step == 0)  { trig_stab(6, 0.35f); trig_kick(); trig_crash(); }
            if (step == 10) { trig_stab(6, 0.30f); trig_kick(); }
            return;
        }
    }
    // string ostinato 16ths, 2 detuned saws
    if (strings_on) {
        int tone = ost_pat[step];
        int midi = chord_tone(bar, tone, race ? 36 : 24);
        float g = str_gain * (step % 4 == 0 ? 1.15f : 0.9f);
        note_on(&v_str1, midi, g, 0.16f); v_str1.fr *= 1.0035f;
        note_on(&v_str2, midi, g, 0.16f); v_str2.fr *= 0.9965f;
    }
    // piano / sleigh-bell arp 8ths
    if ((step & 1) == 0) {
        int tone = arp_pat[step / 2];
        int midi = chord_tone(bar, tone, race ? 24 : 36);
        note_on(&v_arp, midi, (race ? 0.20f : AUD_BELLS_VOL * 0.55f), race ? 0.22f : 0.45f);
    }
    // guitar palm-mute power riff 8ths
    if (guitar && (step & 1) == 0) {
        int accent = (step % 8 == 0 || step % 8 == 6);
        note_on(&v_gtr,  chord_tone(bar, 0, 12), accent ? 0.80f : 0.52f, 0.11f);
        note_on(&v_gtr5, chord_tone(bar, 2, 12), accent ? 0.55f : 0.36f, 0.11f);
    }
    // bass 8ths, octave hop at bar tail
    if (bass_on && (step & 1) == 0) {
        int midi = prog_root[bar & 7] + (step == 14 ? 12 : 0);
        note_on(&v_bass, midi, 0.85f, 0.20f);
    }
    // choir pad, retrigger per bar (slow attack via env smoothing in render)
    if (pad_on && step == 0) {
        note_on(&v_pad1, chord_tone(bar, 0, 12), 0.34f, 2.8f);
        note_on(&v_pad2, chord_tone(bar, 1, 12), 0.28f, 2.8f);
    }
    // lead melody
    if (lead_on) {
        int idx = race ? ((bar & 3) * 16 + step) : ((bar - 8) * 16 + step);
        int n = lead_seq[idx];
        if (n) {
            lead_midi_cur = n + (race && bar >= 6 ? 0 : 0);
            note_on(&v_lead, lead_midi_cur, 0.62f, 0.55f);
        } else if (v_lead.env < 0.30f) {
            v_lead.env = 0.30f; // sustain floor while phrase holds
        }
    }
    // drums
    if (drums) {
        if (race) { if (step % 4 == 0) trig_kick(); }
        else if (step == 0 || step == 8 || step == 10) trig_kick();
        if (step == 4 || step == 12) trig_snare();
        if (bar == 15 && step >= 8) trig_snare();           // fill into loop
        if (step % 2 == 0) trig_hat(step % 4 == 2 ? 0.55f : 0.30f);
        if (step == 0 && (bar == 4 || bar == 8 || (race && (bar & 3) == 0))) {
            trig_timp(prog_root[bar & 7]);
            if (!race) trig_crash();
        }
    }
}

static void mus_set_mode(int mode) {
    mus_mode = mode; mus_bar = 0; mus_step = 0; mus_step_acc = 0;
    fanfare_t = 0; fanfare_hit = 0;
    if (mode == MUS_TITLE) mus_samples_per_step = AUD_SR * 60.0f / AUD_TITLE_BPM / 4.0f;
    if (mode == MUS_RACE)  mus_samples_per_step = AUD_SR * 60.0f / AUD_RACE_BPM / 4.0f;
    if (mode == MUS_TITLE || mode == MUS_RACE) mus_trigger_step();
    aud_music_bar = 0;
}
// fanfare: power hits Dm Bb F Dm at 0 / .55 / 1.1 / 1.65s, ring out to ~3.8s
static const int fanfare_bars[4] = {0, 1, 2, 0};
static void fanfare_update(void) {
    static const int hit_at[4] = {0, 12128, 24255, 36383};
    if (fanfare_hit < 4 && fanfare_t >= hit_at[fanfare_hit]) {
        int bar = fanfare_bars[fanfare_hit];
        int last = fanfare_hit == 3;
        trig_stab(bar, last ? 1.4f : 0.45f);
        trig_kick();
        if (fanfare_hit == 0 || last) trig_crash();
        float bf[4];
        for (int i = 0; i < 4; i++) bf[i] = mfreq[chord_tone(bar, i == 3 ? 3 : i, 36)];
        trig_bells(bf);
        duck_env = 1.0f;
        fanfare_hit++;
    }
    fanfare_t++;
    if (fanfare_t > (int)(3.9f * AUD_SR)) mus_set_mode(MUS_TITLE); // results: title loop, quieter via state gain
}

static void audio_engine_init(void) {
    for (int i = 0; i < 128; i++) mfreq[i] = 440.0f * powf(2.0f, (i - 69) / 12.0f);
    mus_set_mode(MUS_TITLE);
}

// Render n mono samples. Called from audio task (core 1).
static void audio_render(float *out, int n) {
    // poll game events
    if (aud_ev_collect != seen_collect) { seen_collect = aud_ev_collect; trig_collect(); }
    if (aud_beep_seq != seen_beep) { seen_beep = aud_beep_seq; trig_beep(aud_beep_go); }
    if (aud_tick != seen_tick) { seen_tick = aud_tick; trig_tick(); }
    if (aud_thud) { aud_thud = 0; trig_thud(); }
    if (aud_boosting && !prev_boosting) { boost_glide_t = 0; boost_glide_ph = 0; boost_glide_lp = 0; }
    prev_boosting = aud_boosting;

    float music_target = (aud_mode == 0) ? AUD_MUSIC_VOL : 0.0f;
    if (aud_settings_open) music_target *= 0.30f; // duck under settings
    if (aud_state == 3 && mus_mode == MUS_TITLE) music_target *= 0.55f; // results quiet
    float all_target = (aud_mode < 2) ? 1.0f : 0.0f;
    static float music_gain, all_gain;
    music_gain += (music_target - music_gain) * 0.02f;
    all_gain += (all_target - all_gain) * 0.02f;
    if (master_ramp < 1.0f) master_ramp += n / (0.12f * AUD_SR); // 120ms fade-in, no pop

    float pct = aud_speed_pct;
    float eng_target_fr = 70.0f + pct * 115.0f + (aud_boosting ? 42.0f : 0.0f);
    float eng_gain_target = 0.0f;
    if (aud_state == 1) eng_gain_target = 0.55f;        // rev at line
    else if (aud_state == 2) eng_gain_target = 0.80f;
    else if (aud_state == 3) eng_gain_target = 0.30f;
    static float eng_gain;
    eng_gain += (eng_gain_target - eng_gain) * 0.01f;

    for (int i = 0; i < n; i++) {
        // --- sequencer advance (sample-accurate) ---
        if (mus_mode == MUS_TITLE || mus_mode == MUS_RACE) {
            mus_step_acc += 1.0f;
            if (mus_step_acc >= mus_samples_per_step) {
                mus_step_acc -= mus_samples_per_step;
                mus_step++;
                if (mus_step >= 16) {
                    mus_step = 0;
                    mus_bar++;
                    int bars = (mus_mode == MUS_TITLE) ? 16 : 8;
                    if (mus_bar >= bars) mus_bar = 0;
                    aud_music_bar = mus_bar;
                }
                mus_trigger_step();
            }
        } else if (mus_mode == MUS_FANFARE) {
            fanfare_update();
        }

        float music = 0.0f;
        // strings: detuned saws through 1-pole LP ~3kHz
        if (v_str1.env > 0.001f) {
            ph_adv(&v_str1.ph, v_str1.fr); ph_adv(&v_str2.ph, v_str2.fr);
            float s = osc_saw(v_str1.ph) * v_str1.env + osc_saw(v_str2.ph) * v_str2.env;
            v_str1.lp += 0.42f * (s - v_str1.lp);
            music += v_str1.lp * 0.55f;
            v_str1.env *= v_str1.dec; v_str2.env *= v_str2.dec;
        }
        // arp / bells: sine + inharmonic partial, exp decay
        if (v_arp.env > 0.001f) {
            ph_adv(&v_arp.ph, v_arp.fr);
            float s = sinf(v_arp.ph * 6.28318f) + 0.35f * sinf(v_arp.ph * 6.28318f * 2.76f);
            music += s * v_arp.env * 0.8f;
            v_arp.env *= v_arp.dec;
        }
        // guitar: saw+square+fifth, soft clip, LP ~2kHz
        if (v_gtr.env > 0.001f) {
            ph_adv(&v_gtr.ph, v_gtr.fr); ph_adv(&v_gtr5.ph, v_gtr5.fr);
            float s = osc_saw(v_gtr.ph) * v_gtr.env
                    + (v_gtr.ph < 0.5f ? 0.6f : -0.6f) * v_gtr.env
                    + osc_saw(v_gtr5.ph) * v_gtr5.env;
            s = soft_clip(s * 1.6f);
            v_gtr.lp += 0.30f * (s - v_gtr.lp);
            music += v_gtr.lp * 0.85f;
            v_gtr.env *= v_gtr.dec; v_gtr5.env *= v_gtr5.dec;
        }
        // lead: vibrato saw, soft clip
        if (v_lead.env > 0.001f) {
            ph_adv(&lead_vib_ph, 5.2f);
            float vib = 1.0f + 0.006f * sinf(lead_vib_ph * 6.28318f);
            ph_adv(&v_lead.ph, v_lead.fr * vib);
            float s = soft_clip(osc_saw(v_lead.ph) * 1.8f);
            v_lead.lp += 0.38f * (s - v_lead.lp);
            music += v_lead.lp * v_lead.env * 0.75f;
            v_lead.env *= v_lead.dec;
        }
        // choir pad: detuned saws, dark LP, tremolo
        if (v_pad1.env > 0.001f) {
            ph_adv(&v_pad1.ph, v_pad1.fr * 1.002f);
            ph_adv(&v_pad2.ph, v_pad2.fr * 0.998f);
            float s = osc_saw(v_pad1.ph) * v_pad1.env + osc_saw(v_pad2.ph) * v_pad2.env;
            v_pad1.lp += 0.07f * (s - v_pad1.lp);
            float trem = 0.85f + 0.15f * sinf(lead_vib_ph * 6.28318f * 0.92f);
            music += v_pad1.lp * 1.5f * trem;
            v_pad1.env *= v_pad1.dec; v_pad2.env *= v_pad2.dec;
        }
        // bass: triangle + harmonic (speaker reads harmonics, not sub)
        if (v_bass.env > 0.001f) {
            ph_adv(&v_bass.ph, v_bass.fr);
            float s = osc_tri(v_bass.ph) + 0.45f * sinf(v_bass.ph * 12.56637f);
            music += s * v_bass.env * 0.55f;
            v_bass.env *= v_bass.dec;
        }
        // drums
        float nz = aud_noise();
        d_noise_lp += 0.22f * (nz - d_noise_lp);
        float hp = nz - d_noise_lp;
        if (d_kick_env > 0.001f) {
            float fr = 52.0f + 110.0f * d_kick_env * d_kick_env;
            ph_adv(&d_kick_ph, fr);
            music += sinf(d_kick_ph * 6.28318f) * d_kick_env * 0.95f
                   + hp * d_kick_env * 0.12f;
            d_kick_env *= 0.99955f; // ~90ms
        }
        if (d_snare_env > 0.001f) {
            music += (hp * 0.85f + sinf(d_kick_ph * 6.28318f) * 0.15f) * d_snare_env * 0.65f;
            d_snare_env *= 0.99925f; // ~60ms
        }
        if (d_hat_env > 0.001f) {
            music += hp * d_hat_env * 0.30f;
            d_hat_env *= 0.99820f; // ~25ms
        }
        if (d_crash_env > 0.001f) {
            music += hp * d_crash_env * 0.42f;
            d_crash_env *= 0.99988f; // ~380ms
        }
        if (d_timp_env > 0.001f) {
            ph_adv(&d_timp_ph, d_timp_fr);
            music += (sinf(d_timp_ph * 6.28318f) + 0.4f * sinf(d_timp_ph * 12.56637f))
                   * d_timp_env * 0.70f;
            d_timp_env *= 0.99982f; // ~250ms
        }
        duck_env *= 0.99982f;
        music *= music_gain * (1.0f - 0.45f * duck_env);

        // --- engine ---
        eng_fr += (eng_target_fr - eng_fr) * 0.0006f;
        ph_adv(&eng_ph, eng_fr);
        ph_adv(&eng_put_ph, 20.0f + pct * 38.0f + (aud_boosting ? 14.0f : 0.0f));
        float eng_raw = osc_saw(eng_ph) * 0.55f + osc_tri(eng_ph) * 0.45f
                      + 0.30f * sinf(eng_ph * 12.56637f);
        eng_lp += 0.16f * (eng_raw - eng_lp);
        // gated putter: pulses only, silence between (piezo drone fix)
        float put_raw = sinf(eng_put_ph * 6.28318f);
        float putter = put_raw > 0.25f ? (put_raw - 0.25f) * 1.33f : 0.0f;
        float engine = eng_lp * putter * eng_gain * AUD_ENGINE_VOL
                     * (1.0f - 0.30f * duck_env);
        if (aud_boosting) engine += hp * 0.05f * eng_gain; // boost hiss edge

        // --- continuous SFX ---
        float sfx = 0.0f;
        whoosh_gain += ((aud_boosting ? 1.0f : 0.0f) - whoosh_gain) * 0.0012f;
        if (whoosh_gain > 0.002f) {
            float coeff = 0.10f + 0.06f * sinf(eng_put_ph * 6.28318f * 0.11f);
            whoosh_lp += coeff * (nz - whoosh_lp);
            sfx += (whoosh_lp - d_noise_lp * 0.4f) * whoosh_gain * 0.55f;
        }
        if (boost_glide_t < 0.55f * AUD_SR) {
            float k = boost_glide_t / (0.55f * AUD_SR);
            float fr = 280.0f * powf(3.14f, k); // 280 -> 880 glide
            ph_adv(&boost_glide_ph, fr);
            float raw = osc_saw(boost_glide_ph);
            boost_glide_lp += (0.08f + 0.5f * k) * (raw - boost_glide_lp);
            sfx += boost_glide_lp * 0.38f * (1.0f - k * 0.5f);
            boost_glide_t += 1.0f;
        }
        skid_gain += ((aud_braking ? 1.0f : 0.0f) - skid_gain) * 0.002f;
        if (skid_gain > 0.002f) {
            skid_lp1 += 0.38f * (nz - skid_lp1);
            skid_lp2 += 0.07f * (nz - skid_lp2);
            ph_adv(&skid_am_ph, 27.0f);
            float wob = 0.75f + 0.25f * sinf(skid_am_ph * 6.28318f);
            sfx += (skid_lp1 - skid_lp2) * skid_gain * wob * 0.85f;
        }
        rumble_gain += ((aud_offroad && aud_state == 2 ? 1.0f : 0.0f) - rumble_gain) * 0.002f;
        if (rumble_gain > 0.002f) {
            rumble_lp += 0.045f * (nz - rumble_lp);
            ph_adv(&rumble_am_ph, 13.0f);
            ph_adv(&rumble_knock_ph, 185.0f);
            float knock = sinf(rumble_knock_ph * 6.28318f)
                        * (0.5f + 0.5f * sinf(rumble_am_ph * 6.28318f));
            sfx += (rumble_lp * 1.5f + knock * 0.35f) * rumble_gain * 0.80f;
        }
        // collect / bells arpeggio
        if (sfx_collect_idx < 4) {
            if (sfx_collect_timer <= 0) {
                sfx_collect_env = 1.0f; sfx_collect_ph = 0;
                sfx_collect_timer = (int)(0.055f * AUD_SR);
                sfx_collect_idx++;
            }
            sfx_collect_timer--;
        }
        if (sfx_collect_env > 0.001f && sfx_collect_idx > 0) {
            float fr = sfx_bell_freqs[sfx_collect_idx - 1];
            ph_adv(&sfx_collect_ph, fr);
            float s = sinf(sfx_collect_ph * 6.28318f)
                    + 0.30f * sinf(sfx_collect_ph * 6.28318f * 2.76f);
            sfx += s * sfx_collect_env * (sfx_bell_mode ? 0.34f : 0.55f);
            sfx_collect_env *= 0.99955f;
        }
        // countdown beep
        if (sfx_beep_left > 0) {
            sfx_beep_left--;
            ph_adv(&sfx_beep_ph, sfx_beep_fr);
            float env = sfx_beep_left > (int)(0.22f * AUD_SR) ? 1.0f
                      : sfx_beep_left / (0.22f * AUD_SR);
            sfx += (sinf(sfx_beep_ph * 6.28318f)
                 + 0.35f * (sfx_beep_ph < 0.5f ? 1.0f : -1.0f)) * env * 0.55f;
        }
        // collision thud
        if (sfx_thud_env > 0.001f) {
            float fr = 65.0f + 175.0f * sfx_thud_env;
            ph_adv(&sfx_thud_ph, fr);
            sfx_thud_lp += 0.10f * (nz - sfx_thud_lp);
            sfx += (sinf(sfx_thud_ph * 6.28318f) * 0.9f + sfx_thud_lp * 1.3f)
                 * sfx_thud_env * 0.85f;
            sfx_thud_env *= 0.99970f; // ~150ms body, tail to .45s
        }
        // menu tick
        if (sfx_tick_env > 0.001f) {
            ph_adv(&sfx_tick_ph, 2100.0f);
            sfx += sinf(sfx_tick_ph * 6.28318f) * sfx_tick_env * 0.22f;
            sfx_tick_env *= 0.99750f; // ~18ms
        }

        float mix = music + engine + sfx * AUD_SFX_VOL;
        out[i] = soft_clip(mix * 1.15f) * AUD_MASTER_VOL * all_gain
               * (aud_vol_pct / 100.0f)
               * (master_ramp > 1.0f ? 1.0f : master_ramp);
    }
}
// AUDIO_ENGINE_END

// Music+SFX synth -> buzzer PWM (GPIO3) via m5_audio_write, 48k stereo.
#define AUD_OUT_RATE 48000
static void aud_play_test_tone(int rate) {
    static int16_t buf[512 * 2];
    static const float freqs[3] = {660.0f, 880.0f, 1320.0f};
    for (int note = 0; note < 3; note++) {
        int total = rate * 2 / 5;
        float ph = 0;
        for (int n = 0; n < total; n += 512) {
            int frames = total - n < 512 ? total - n : 512;
            for (int i = 0; i < frames; i++) {
                int mm = n + i;
                float env = 1.0f;
                int fade = rate / 100;
                if (mm < fade) env = (float)mm / fade;
                if (mm > total - fade) env = (float)(total - mm) / fade;
                ph += freqs[note] / rate; if (ph >= 1.0f) ph -= 1.0f;
                int16_t v = (int16_t)(sinf(ph * 6.28318f) * 0.8f * env * 30000.0f);
                buf[i * 2] = v; buf[i * 2 + 1] = v;
            }
#ifndef ELF_HOST
            m5_audio_write(buf, frames);
#endif
        }
    }
}
#ifndef ELF_HOST
static void audio_task(void *arg) {
    (void)arg;
    audio_engine_init();
    aud_ok = true;
    printf("AUDIO TSO theme + SFX synth -> buzzer PWM mode=%d (gear=settings)\n", aud_mode);
    static int16_t buf[512 * 2];
    static float mono[256];
    if (aud_mode < 2) aud_play_test_tone(AUD_OUT_RATE);
    int last_state = -1;
    int seen_test_req = aud_test_req;
    while (1) {
        if (aud_test_req != seen_test_req) {
            seen_test_req = aud_test_req;
            aud_play_test_tone(AUD_OUT_RATE);
            aud_test_result_cfg = 1; aud_test_result = 1;
            continue;
        }
        int st = aud_state;
        if (st != last_state) {
            last_state = st;
            if (st == 0) { mus_set_mode(MUS_TITLE); }
            else if (st == 1) { mus_mode = MUS_OFF; trig_stab(0, 0.40f); trig_kick(); }
            else if (st == 2) { mus_set_mode(MUS_RACE); }
            else if (st == 3) { mus_set_mode(MUS_FANFARE); }
        }
        int64_t t0 = esp_timer_get_time();
        audio_render(mono, 256);
        if (esp_timer_get_time() - t0 > 10000) aud_underruns++;
        float peak = 0;
        for (int i = 0; i < 256; i++) {
            float a = fabsf(mono[i]);
            if (a > peak) peak = a;
        }
        for (int i = 0; i < 512; i++) {
            float pos = i * 0.5f;
            int idx = (int)pos;
            float frac = pos - idx;
            float cur = mono[idx < 256 ? idx : 255];
            float nxt = mono[idx + 1 < 256 ? idx + 1 : 255];
            float v = cur + (nxt - cur) * frac;
            int32_t smp = (int32_t)(v * 30000.0f);
            if (smp > 27852) smp = 27852;
            if (smp < -27852) smp = -27852;
            buf[i * 2] = (int16_t)smp;
            buf[i * 2 + 1] = (int16_t)smp;
        }
        int pm = (int)(peak * 1000.0f);
        if (pm > aud_peak_milli) aud_peak_milli = pm;
        m5_audio_write(buf, 512); // jack music -> buzzer PWM, blocking pace
    }
}
#endif


// ---------- buzzer SFX (GPIO44 LEDC square wave, non-blocking) ----------
// The puck's unplugged voice. Respects aud_mode==2 mute + buzzer_on toggle.
enum { BZ_TICK, BZ_VOL, BZ_COUNT_LO, BZ_COUNT_GO, BZ_COLLECT, BZ_BOOST,
       BZ_THUD, BZ_FANFARE, BZ_BOOT };
typedef struct { int ev; int arg; } bz_cmd_t;
#ifndef ELF_HOST
static QueueHandle_t bz_queue;
static void buzzer_trigger(int ev, int arg) {
    if (!bz_queue || !buzzer_on || aud_mode >= 2) return;
    bz_cmd_t c = {ev, arg};
    xQueueSend(bz_queue, &c, 0); // drop if full (tick spam)
}
typedef struct { int f0, f1, ms, gap_ms, duty_pct; } bz_note_t;
static void bz_play(const bz_note_t *notes, int n) {
    for (int i = 0; i < n; i++) {
        const bz_note_t *nt = &notes[i];
        int steps = nt->ms / 10; if (steps < 1) steps = 1;
        for (int k = 0; k < steps; k++) {
            int f = nt->f0 + (nt->f1 - nt->f0) * k / steps;
            if (f < 60) f = 60;
            m5_buzzer_set(f);
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        m5_buzzer_set(0);
        if (nt->gap_ms) vTaskDelay(pdMS_TO_TICKS(nt->gap_ms));
    }
}
static void buzzer_task(void *arg) {
    (void)arg;
    m5_buzzer_init();
    printf("BUZZER GPIO3 via m5dial_hal init OK on=%d\n", buzzer_on);
    bz_cmd_t c;
    while (1) {
        if (xQueueReceive(bz_queue, &c, portMAX_DELAY) != pdTRUE) continue;
        if (!buzzer_on || aud_mode >= 2) continue;
        switch (c.ev) {
        case BZ_TICK: { static const bz_note_t n[] = {{2093,2093,20,0,25}}; bz_play(n,1); break; }
        case BZ_VOL: { bz_note_t n[] = {{1200 + c.arg * 10, 1200 + c.arg * 10, 40, 0, 35}}; bz_play(n,1); break; }
        case BZ_COUNT_LO: { static const bz_note_t n[] = {{988,988,140,0,40}}; bz_play(n,1); break; }
        case BZ_COUNT_GO: { static const bz_note_t n[] = {{1568,1568,320,0,45}}; bz_play(n,1); break; }
        case BZ_COLLECT: { static const bz_note_t n[] = {{1568,1568,50,15,35},{2093,2093,80,0,35}}; bz_play(n,2); break; }
        case BZ_BOOST: { static const bz_note_t n[] = {{700,1800,190,0,35}}; bz_play(n,1); break; }
        case BZ_THUD: { static const bz_note_t n[] = {{220,90,200,0,50}}; bz_play(n,1); break; }
        case BZ_FANFARE: { static const bz_note_t n[] = {{587,587,150,30,40},{466,466,150,30,40},{698,698,150,30,40},{587,587,380,0,45}}; bz_play(n,4); break; }
        case BZ_BOOT: { static const bz_note_t n[] = {{660,660,110,25,35},{880,880,110,25,35},{1320,1320,180,0,35}}; bz_play(n,3); break; }
        }
    }
}
static void buzzer_init(void) {
    bz_queue = xQueueCreate(8, sizeof(bz_cmd_t));
    xTaskCreatePinnedToCore(buzzer_task, "buzzer", 4096, NULL, 4, NULL, 1);
}
#else
static void buzzer_trigger(int ev, int arg) { (void)ev; (void)arg; }
static void buzzer_init(void) {}
#endif


// (Bluetooth A2DP section stripped entirely)

// ---------- track ----------
#define SEG_LEN 200.0f
#define ROAD_W 2000.0f
#define CAM_H 1150.0f
#define CAM_DEPTH 0.84f
#define PLAYER_Z (CAM_H * CAM_DEPTH)
#define DRAW_DIST 90
#define MAX_SEG 3400
#define MAX_SPEED (SEG_LEN * 62.0f)     // world units/s
#define CRUISE_SPEED (MAX_SPEED * 0.72f)
#define OFFROAD_LIMIT (MAX_SPEED * 0.26f)

enum { SPR_NONE = 0, SPR_TREE, SPR_ROCK, SPR_SIGN, SPR_CONE };
typedef struct {
    float curve;      // -6..6
    float y1, y2;     // world height at segment start/end
    int8_t spr_type;
    float spr_off;    // in road half-widths
    int8_t cone;      // pinecone present (offset in cone_off)
    float cone_off;
    uint8_t hit;      // 1 collision, 2 near-miss scored
    uint8_t taken;    // cone collected
    uint8_t power;    // 0 none 1 golden cone 2 shield leaf 3 magnet
} seg_t;
static seg_t *track; // internal RAM (no PSRAM): MAX_SEG x sizeof(seg_t)
static int nseg, finish_seg;
static uint32_t rng_state;
static uint32_t rnd(void) { rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5; return rng_state; }
static float rndf(void) { return (rnd() >> 8) / 16777216.0f; }
static float ease_in(float a, float b, float t) { return a + (b - a) * t * t; }
static float ease_inout(float a, float b, float t) { return a + (b - a) * (-cosf(t * 3.14159f) / 2 + 0.5f); }

// Improvement 1: four named trails/biomes, fixed seeds for fair bests/ghost.
typedef struct { const char *name; uint32_t seed; int target; float curve_k, hill_k;
    uint8_t sky[3], sky2[3], grass[3], grass2[3], road[3], fog[3], mount[3]; } trail_t;
static const trail_t TRAILS[4] = {
 {"PINE RIDGE",0xE1F0FF,2350,1.00f,1.00f,{38,96,196},{158,192,166},{52,122,56},{44,108,50},{146,112,78},{150,190,220},{74,104,128}},
 {"SUNSET CANYON",0xC0FFEE,2050,1.18f,0.72f,{72,52,128},{248,138,72},{166,104,58},{148,88,48},{150,96,62},{238,166,112},{128,72,82}},
 {"SNOWCAP PASS",0x51A7C3,2650,0.88f,1.28f,{92,138,198},{220,238,248},{218,232,238},{196,218,232},{118,126,138},{205,226,242},{104,128,158}},
 {"MOONLIT MUD",0xB001E5,2950,1.28f,0.9f,{8,16,52},{42,58,104},{28,66,48},{22,54,42},{92,72,58},{70,92,128},{30,44,76}},
};
static int trail_idx;
static void build_track(uint32_t seed) {
    if (!track) track = heap_caps_malloc(sizeof(seg_t) * MAX_SEG, MALLOC_CAP_INTERNAL);
    rng_state = seed ? seed : 1;
    nseg = 0;
    float y = 0;
    // helper lambda via macro-free loop sections
    typedef struct { int enter, hold, leave; float curve, dy; } sect_t;
    // start straight
    sect_t sects[64];
    int ns = 0;
    sects[ns++] = (sect_t){10, 15, 10, 0, 0};
    float total_y = 0;
    while (ns < 60) {
        int len = 25 + (int)(rndf() * 35);
        float curve = (rndf() * 2 - 1);
        curve = curve * curve * (curve < 0 ? -6.0f : 6.0f) * TRAILS[trail_idx].curve_k;
        if (ns % 5 == 4) curve *= 0.25f;                    // breather straight-ish
        float dy = (rndf() * 2 - 1) * 2600.0f * TRAILS[trail_idx].hill_k;
        if (total_y > 3000) dy = -fabsf(dy);
        if (total_y < -1500) dy = fabsf(dy);
        total_y += dy;
        sects[ns++] = (sect_t){len / 3, len / 3, len - 2 * (len / 3), curve, dy};
        int approx = 0;
        for (int i = 0; i < ns; i++) approx += sects[i].enter + sects[i].hold + sects[i].leave;
        if (approx > TRAILS[trail_idx].target) break;
    }
    sects[ns++] = (sect_t){15, 10, 15, 0, -total_y}; // flatten to finish
    float last_curve = 0;
    for (int s = 0; s < ns; s++) {
        int total = sects[s].enter + sects[s].hold + sects[s].leave;
        float y_start = y;
        for (int i = 0; i < total && nseg < MAX_SEG - 120; i++) {
            float t = (float)i / total;
            float curve;
            if (i < sects[s].enter) curve = ease_inout(last_curve, sects[s].curve, (float)i / sects[s].enter);
            else if (i < sects[s].enter + sects[s].hold) curve = sects[s].curve;
            else curve = ease_inout(sects[s].curve, 0, (float)(i - sects[s].enter - sects[s].hold) / sects[s].leave);
            float y_next = y_start + sects[s].dy * ease_inout(0, 1, (float)(i + 1) / total);
            track[nseg].curve = curve;
            track[nseg].y1 = y;
            track[nseg].y2 = y_next;
            track[nseg].spr_type = SPR_NONE;
            track[nseg].cone = 0;
            track[nseg].hit = 0;
            track[nseg].taken = 0;
            track[nseg].power = 0;
            y = y_next;
            nseg++;
        }
        last_curve = 0;
    }
    finish_seg = nseg - 30;
    // runoff segments past finish (flat, straight) for draw distance
    for (int i = 0; i < 110 && nseg < MAX_SEG; i++) {
        track[nseg].curve = 0; track[nseg].y1 = y; track[nseg].y2 = y;
        track[nseg].spr_type = SPR_NONE; track[nseg].cone = 0;
        track[nseg].hit = 0; track[nseg].taken = 0; track[nseg].power = 0;
        nseg++;
    }
    // roadside sprites
    for (int i = 18; i < finish_seg + 60; i++) {
        float r = rndf();
        float side = rndf() < 0.5f ? -1 : 1;
        if (r < 0.42f) {
            track[i].spr_type = SPR_TREE;
            track[i].spr_off = side * (1.75f + rndf() * 2.2f);
        } else if (r < 0.455f && i > 60) {
            track[i].spr_type = SPR_ROCK;
            track[i].spr_off = side * (1.28f + rndf() * 0.25f);
        } else if (r < 0.485f && i > 60) {
            track[i].spr_type = SPR_SIGN;
            track[i].spr_off = side * 1.38f;
        }
    }
    // pinecone lines: arcs of 6
    for (int i = 90; i < finish_seg - 40; ) {
        float base_off = rndf() * 1.2f - 0.6f;
        float sweep = rndf() * 1.0f - 0.5f;
        for (int k = 0; k < 6; k++) {
            track[i + k * 2].cone = 1;
            track[i + k * 2].cone_off = base_off + sweep * sinf(k / 5.0f * 3.14159f);
        }
        i += 130 + (int)(rndf() * 110);
    }
    // Improvement 4: golden cone / shield leaf / magnet pickups.
    for (int i = 260, k = 0; i < finish_seg - 80; i += 430, k++) {
        track[i].power = 1 + (k % 3);
        track[i].cone_off = (k % 2) ? 0.45f : -0.45f;
    }
    printf("TRACK trail=%s seed=%lu segs=%d finish_seg=%d length=%.0f world units\n", TRAILS[trail_idx].name,
           (unsigned long)seed, nseg, finish_seg, finish_seg * SEG_LEN);
}

// ---------- game state ----------
enum { ST_TITLE, ST_COUNTDOWN, ST_RACE, ST_FINISH };
static int state = ST_TITLE;
static float position;       // world units along track (camera z base)
static float player_x;       // -2..2, road half width = 1
static float speed;
static float steer;          // -1..1 knob-integrated
static float boost_meter = 0.5f;
static int cones;
static float race_time;
static float countdown_t;
static int countdown_last;
static float shake_t;
static float finish_time;
static int best_ms, best_cones;
static int best_trail_ms[4], best_trail_cones[4];
static int xp_total, total_cones_life, total_races_life;
static int access_preset; // 0 normal 1 sensitive 2 gentle 3 inverted 4 calm
static int score_pts, combo, combo_best, near_misses, checkpoints_hit;
static float combo_t, banner_t, magnet_t, drift_charge, drift_boost_t;
static int shield_on, last_checkpoint;
static char banner_text[40];
static int quality_level = 2; // adaptive draw distance 0..2
static int run_count;
static float sky_scroll;     // parallax from curves
static float dust_t;
typedef struct { float x, y, vx, vy, life; } particle_t;
static particle_t parts[64];
static int part_head;
static void spawn_dust(float x, float y, int n, uint16_t dummy) {
    (void)dummy;
    for (int i = 0; i < n; i++) {
        particle_t *p = &parts[part_head++ & 63];
        p->x = x + (rndf() * 40 - 20);
        p->y = y + (rndf() * 8 - 4);
        p->vx = (rndf() * 2 - 1) * 46;
        p->vy = -20 - rndf() * 46;
        p->life = 0.45f + rndf() * 0.4f;
    }
}

// ---------- sprite painters (screen space, base at cx,by, height h) ----------
static void draw_tree(int cx, int by, int h, int variant) {
    if (h < 4) { rect(cx - 1, by - h, 3, h, C(24, 70, 34)); return; }
    int trunk_h = h / 6;
    rect(cx - h / 28 - 1, by - trunk_h, h / 14 + 2, trunk_h, C(92, 58, 34));
    uint16_t dark = variant ? C(18, 74, 38) : C(22, 88, 44);
    uint16_t lite = variant ? C(34, 112, 54) : C(42, 130, 62);
    // three stacked canopy triangles, lit from left
    for (int i = 0; i < 3; i++) {
        int ty = by - trunk_h - (h - trunk_h) * (i + 1) / 3;
        int byy = by - trunk_h - (h - trunk_h) * i / 3 + h / 14;
        int half = (h / 3) * (3 - i) / 3 + h / 12;
        tri(cx, ty, cx - half, byy, cx, byy, lite);
        tri(cx, ty, cx, byy, cx + half, byy, dark);
    }
}
static void draw_rock(int cx, int by, int h) {
    if (h < 3) { rect(cx - 2, by - h, 4, h, C(120, 118, 112)); return; }
    int w = h * 3 / 2;
    tri(cx - w / 2, by, cx - w / 4, by - h, cx + w / 6, by - h, C(150, 148, 140));
    tri(cx - w / 2, by, cx + w / 6, by - h, cx + w / 2, by, C(105, 103, 98));
    tri(cx - w / 4, by - h, cx + w / 6, by - h, cx, by - h / 2, C(178, 175, 166));
}
static void draw_sign(int cx, int by, int h, int dir) {
    if (h < 6) { rect(cx - 1, by - h, 3, h, C(120, 90, 50)); return; }
    rect(cx - h / 40 - 1, by - h * 3 / 4, h / 20 + 2, h * 3 / 4, C(110, 82, 48));
    int bw = h * 3 / 4, bh = h / 3;
    rect(cx - bw / 2, by - h, bw, bh, C(196, 120, 36));
    rect(cx - bw / 2, by - h, bw, 2, C(240, 180, 90));
    // arrow
    int ay = by - h + bh / 2;
    tri(cx + dir * bw / 3, ay, cx - dir * bw / 6, ay - bh / 3, cx - dir * bw / 6, ay + bh / 3, C(40, 26, 14));
}
static void draw_cone(int cx, int by, int h, float t) {
    int bob = (int)(sinf(t * 5 + cx * 0.05f) * h * 0.08f);
    int cy = by - h / 2 + bob;
    ellipse(cx, by - 2, h / 3, h / 10 + 1, C(30, 60, 30)); // ground shadow
    ellipse(cx, cy, h / 3, h / 2, C(150, 92, 40));
    ellipse(cx - h / 10, cy - h / 8, h / 5, h / 3, C(196, 132, 62));
    // scale crosshatch
    uint16_t dk = C(96, 56, 24);
    for (int i = -1; i <= 1; i++) {
        thick_line(cx - h / 4, cy + i * h / 5, cx + h / 4, cy + i * h / 5 - h / 6, 1, dk);
        thick_line(cx - h / 4, cy + i * h / 5 - h / 6, cx + h / 4, cy + i * h / 5, 1, dk);
    }
    ellipse(cx, cy - h / 2, h / 8 + 1, h / 10 + 1, C(70, 130, 60)); // sprig
}

// ---------- cart (rear 3/4, elf driver) ----------
static void draw_cart(int cx, int by, float steer_v, float bounce, float t, int boosting) {
    int lean = (int)(steer_v * 9);
    int bob = (int)(sinf(t * 22) * bounce * 2.2f);
    by += bob;
    // shadow
    ellipse(cx, by + 4, 62, 10, C(24, 52, 26));
    if (boosting) { // flame
        int fl = 16 + (int)(rndf() * 14);
        tri(cx - 16, by - 12, cx - 6, by - 12, cx - 11, by - 12 + fl, C(255, 150, 40));
        tri(cx + 6, by - 12, cx + 16, by - 12, cx + 11, by - 12 + fl, C(255, 150, 40));
        tri(cx - 13, by - 12, cx - 9, by - 12, cx - 11, by - 6 + fl, C(255, 220, 120));
        tri(cx + 9, by - 12, cx + 13, by - 12, cx + 11, by - 6 + fl, C(255, 220, 120));
    }
    // rear tires (big, knobby)
    for (int s = -1; s <= 1; s += 2) {
        int tx = cx + s * 44;
        ellipse(tx, by - 20, 19, 23, C(18, 18, 20));
        ellipse(tx, by - 20, 15, 19, C(34, 34, 38));
        for (int i = 0; i < 5; i++) // tread lugs
            rect(tx - 16, by - 40 + i * 10, 5, 5, C(52, 52, 58));
        ellipse(tx, by - 20, 8, 9, C(150, 150, 155)); // hub
        ellipse(tx, by - 20, 3, 4, C(70, 70, 75));
        // mud flap
        rect(tx - 12, by - 16, 24, 14, C(24, 24, 28));
    }
    // front tires peeking
    ellipse(cx - 52 + lean / 2, by - 34, 10, 13, C(22, 22, 25));
    ellipse(cx + 52 + lean / 2, by - 34, 10, 13, C(22, 22, 25));
    // chassis / body tub
    int bx = cx + lean / 2;
    uint16_t body_c = xp_total >= 1500 ? C(232,178,52) : xp_total >= 900 ? C(132,72,196) : xp_total >= 400 ? C(42,104,196) : C(178,42,38);
    trap(bx, 46, by - 14, bx + lean / 2, 38, by - 52, body_c);       // rear body (XP color)
    trap(bx, 46, by - 14, bx, 44, by - 24, C(140, 30, 28));                    // lower shade
    rect(bx - 38, by - 56, 76, 8, C(210, 62, 52));                             // rear deck lip
    // side pods
    tri(bx - 46, by - 16, bx - 58, by - 40, bx - 34, by - 48, C(196, 52, 44));
    tri(bx + 46, by - 16, bx + 58, by - 40, bx + 34, by - 48, C(196, 52, 44));
    // exhausts
    rect(bx - 18, by - 22, 9, 10, C(90, 90, 96));
    rect(bx + 9, by - 22, 9, 10, C(90, 90, 96));
    ellipse(bx - 13, by - 13, 4, 3, C(30, 30, 32));
    ellipse(bx + 13, by - 13, 4, 3, C(30, 30, 32));
    // number plate
    rect(bx - 17, by - 46, 34, 17, C(245, 240, 225));
    draw_text(bx - 13, by - 44, "ELF", 2, C(30, 70, 40));
    // roll cage
    int cage_y = by - 96 + bob / 2;
    thick_line(bx - 34, by - 50, bx - 26 + lean, cage_y, 3, C(40, 42, 48));
    thick_line(bx + 34, by - 50, bx + 26 + lean, cage_y, 3, C(40, 42, 48));
    thick_line(bx - 26 + lean, cage_y, bx + 26 + lean, cage_y, 3, C(40, 42, 48));
    thick_line(bx - 26 + lean, cage_y, bx + 30, by - 50, 2, C(52, 54, 60));
    // seat + driver torso (jacket)
    int dx = bx + lean;
    trap(dx, 20, by - 48, dx, 15, by - 74, C(36, 96, 58));
    rect(dx - 20, by - 58, 7, 18, C(30, 82, 50)); // arms
    rect(dx + 13, by - 58, 7, 18, C(30, 82, 50));
    // elf head: skin, pointy ears, green hat with flop + bell
    int hy = by - 86 + bob / 2;
    tri(dx - 13, hy, dx - 30, hy - 9, dx - 12, hy + 7, C(246, 196, 150)); // ears
    tri(dx + 13, hy, dx + 30, hy - 9, dx + 12, hy + 7, C(246, 196, 150));
    ellipse(dx, hy, 14, 15, C(246, 196, 150));
    // hat: band + cone flopping with lean
    ellipse(dx, hy - 9, 15, 7, C(28, 120, 62));
    tri(dx - 13, hy - 10, dx + 13, hy - 10, dx + 4 + lean * 2, hy - 34, C(34, 140, 72));
    tri(dx - 13, hy - 10, dx + 4 + lean * 2, hy - 34, dx - 4, hy - 12, C(24, 104, 54));
    ellipse(dx + 4 + lean * 2, hy - 34, 5, 5, C(250, 205, 70)); // bell
    // goggle strap across back of head
    rect(dx - 14, hy - 3, 28, 5, C(96, 58, 34));
    // scarf tails flapping
    int flap = (int)(sinf(t * 13) * 5);
    tri(dx - 8, hy + 12, dx + 2, hy + 12, dx - 16 + flap, hy + 30, C(214, 48, 44));
    tri(dx + 2, hy + 12, dx + 10, hy + 12, dx - 4 - flap, hy + 34, C(184, 38, 36));
}

// ---------- scene render ----------
static uint16_t mix565(uint16_t a, uint16_t b, float t) {
    uint16_t ua = swap16(a), ub = swap16(b);
    int ar = (ua >> 11) & 31, ag = (ua >> 5) & 63, ab = ua & 31;
    int br = (ub >> 11) & 31, bg = (ub >> 5) & 63, bb = ub & 31;
    int r = ar + (int)((br - ar) * t), g = ag + (int)((bg - ag) * t), bl = ab + (int)((bb - ab) * t);
    return swap16((uint16_t)((r << 11) | (g << 5) | bl));
}
typedef struct { int x1, y1, w1, x2, y2, w2, clip, seg; float scale; } proj_t;
static proj_t proj[DRAW_DIST];

static void render_scene(float t) {
    const trail_t *tr = &TRAILS[trail_idx];
    int sky_step = quality_level == 0 ? 3 : 1; // adaptive quality
    for (int y = 0; y < 196; y += sky_step) {
        float f = y / 196.0f;
        uint16_t c = C(tr->sky[0] + (int)((tr->sky2[0]-tr->sky[0]) * f),
                       tr->sky[1] + (int)((tr->sky2[1]-tr->sky[1]) * f),
                       tr->sky[2] + (int)((tr->sky2[2]-tr->sky[2]) * f));
        rect(0, y, W, sky_step, c);
    }
    rect(0, 196, W, H - 196, C(tr->grass2[0], tr->grass2[1], tr->grass2[2]));
    if (trail_idx == 3) { // moon + stars
        ellipse(282, 58, 20, 20, C(238,242,220)); ellipse(292, 50, 17, 17, C(24,36,76));
        for (int i = 0; i < 42; i++) rect((i*73)%360, (i*37)%150, 2, 2, C(220,232,255));
    }
    if (trail_idx != 3) { // sun / low sunset
        int sy = trail_idx == 1 ? 118 : 58;
        ellipse(282, sy, 27, 27, C(250, 240, 180));
        ellipse(282, sy, 21, 21, trail_idx == 1 ? C(255,150,70) : C(255,226,130));
    }
    // mountains (parallax silhouette)
    int mo = ((int)sky_scroll) % 180;
    for (int i = -1; i < 4; i++) {
        int bx = i * 180 - mo;
        tri(bx - 30, 178, bx + 60, 92, bx + 150, 178, C(tr->mount[0],tr->mount[1],tr->mount[2]));
        tri(bx + 60, 92, bx + 150, 178, bx + 96, 178, C(58, 88, 112));
        tri(bx + 42, 112, bx + 60, 92, bx + 78, 112, C(238, 244, 248)); // snowcap
        tri(bx + 90, 178, bx + 168, 116, bx + 246, 178, C(64, 96, 104));
    }
    // distant treeline
    int to = ((int)(sky_scroll * 2.2f)) % 26;
    for (int x = -26; x < W + 26; x += 26) {
        int tx = x - to;
        tri(tx, 196, tx + 13, 158, tx + 26, 196, C(26, 78, 42));
    }
    rect(0, 190, W, 8, C(30, 86, 46));

    int base_seg = (int)(position / SEG_LEN);
    float base_pct = (position - base_seg * SEG_LEN) / SEG_LEN;
    if (base_seg < 0) base_seg = 0;
    if (base_seg >= nseg - 2) base_seg = nseg - 3;
    float player_y = track[base_seg].y1 + (track[base_seg].y2 - track[base_seg].y1) * base_pct;
    float cam_z = position - PLAYER_Z;
    float x = 0, dx = -(track[base_seg].curve * base_pct);
    int maxy = H;
    int drawn = 0;
    uint16_t fog_c = C(tr->fog[0],tr->fog[1],tr->fog[2]);
    int draw_dist = quality_level == 2 ? DRAW_DIST : quality_level == 1 ? 76 : 62;
    for (int n = 0; n < draw_dist; n++) {
        int si = base_seg + n;
        if (si >= nseg - 1) break;
        seg_t *s = &track[si];
        float z1 = si * SEG_LEN, z2 = z1 + SEG_LEN;
        float dz1 = z1 - cam_z, dz2 = z2 - cam_z;
        proj_t *p = &proj[n];
        p->seg = si; p->clip = maxy;
        if (dz1 < 40) { p->y1 = p->y2 = H + 50; p->scale = 0; drawn = n + 1; continue; }
        float sc1 = CAM_DEPTH / dz1, sc2 = CAM_DEPTH / dz2;
        p->scale = sc1;
        p->x1 = W / 2 + (int)(sc1 * (player_x * ROAD_W - x) * W / 2);
        p->y1 = H / 2 - (int)(sc1 * (s->y1 - (CAM_H + player_y)) * H / 2);
        p->w1 = (int)(sc1 * ROAD_W * W / 2);
        p->x2 = W / 2 + (int)(sc2 * (player_x * ROAD_W - x - dx) * W / 2);
        p->y2 = H / 2 - (int)(sc2 * (s->y2 - (CAM_H + player_y)) * H / 2);
        p->w2 = (int)(sc2 * ROAD_W * W / 2);
        x += dx;
        dx += s->curve;
        drawn = n + 1;
        if (p->y2 >= maxy || p->y1 <= p->y2) continue;
        float fog = (float)n / draw_dist;
        fog = fog * fog * 0.72f;
        int alt = (si / 3) & 1;
        uint16_t grass = mix565(alt ? C(tr->grass[0],tr->grass[1],tr->grass[2]) : C(tr->grass2[0],tr->grass2[1],tr->grass2[2]), fog_c, fog);
        uint16_t rumble = mix565(alt ? C(214, 52, 44) : C(240, 238, 230), fog_c, fog);
        uint16_t road = mix565(alt ? C(tr->road[0],tr->road[1],tr->road[2]) : C(tr->road[0]*9/10,tr->road[1]*9/10,tr->road[2]*9/10), fog_c, fog);
        uint16_t track_c = mix565(C(112, 84, 56), fog_c, fog);
        int ytop = p->y2, ybot = p->y1 < maxy ? p->y1 : maxy;
        rect(0, ytop, W, ybot - ytop + 1, grass);
        trap(p->x1, p->w1 * 118 / 100, p->y1, p->x2, p->w2 * 118 / 100, p->y2, rumble);
        trap(p->x1, p->w1, p->y1, p->x2, p->w2, p->y2, road);
        // tire tracks
        trap(p->x1 - p->w1 * 45 / 100, p->w1 * 15 / 100 + 1, p->y1,
             p->x2 - p->w2 * 45 / 100, p->w2 * 15 / 100 + 1, p->y2, track_c);
        trap(p->x1 + p->w1 * 45 / 100, p->w1 * 15 / 100 + 1, p->y1,
             p->x2 + p->w2 * 45 / 100, p->w2 * 15 / 100 + 1, p->y2, track_c);
        if (si == finish_seg) { // checkered finish strip
            int rows = 2, cols = 8;
            for (int r = 0; r < rows; r++) {
                int yy0 = p->y2 + (p->y1 - p->y2) * r / rows;
                int yy1 = p->y2 + (p->y1 - p->y2) * (r + 1) / rows;
                for (int cix = 0; cix < cols; cix++) {
                    float f0 = -1.0f + 2.0f * cix / cols, f1 = -1.0f + 2.0f * (cix + 1) / cols;
                    int xa = p->x2 + (int)(f0 * p->w2), xb = p->x2 + (int)(f1 * p->w2);
                    int xc = p->x1 + (int)(f0 * p->w1), xd = p->x1 + (int)(f1 * p->w1);
                    uint16_t cc = ((r + cix) & 1) ? C(20, 20, 22) : C(245, 245, 245);
                    trap((xc + xd) / 2, abs(xd - xc) / 2 + 1, yy1, (xa + xb) / 2, abs(xb - xa) / 2 + 1, yy0, cc);
                }
            }
        }
        if (p->y2 < maxy) maxy = p->y2;
    }
    // sprites far -> near
    for (int n = drawn - 1; n >= 0; n--) {
        proj_t *p = &proj[n];
        if (p->scale <= 0) continue;
        seg_t *s = &track[p->seg];
        float fog = (float)n / draw_dist;
        (void)fog;
        if (p->seg == finish_seg) { // arch
            int ah = (int)(2400 * p->scale * H / 2);
            if (ah > 8 && ah < 400) {
                rect(p->x1 - p->w1 - ah / 16, p->y1 - ah, ah / 8 + 2, ah, C(60, 60, 66));
                rect(p->x1 + p->w1 - ah / 16, p->y1 - ah, ah / 8 + 2, ah, C(60, 60, 66));
                int bw = p->w1 * 2 + ah / 4;
                for (int i = 0; i < 10; i++)
                    rect(p->x1 - bw / 2 + bw * i / 10, p->y1 - ah, bw / 10 + 1, ah / 7,
                         (i & 1) ? C(20, 20, 22) : C(245, 245, 245));
                if (ah > 90) draw_text_c(p->x1, p->y1 - ah + ah / 7 + 4, "FINISH", 2, C(255, 220, 90));
            }
        }
        if (s->power && !s->taken) { // pickup icon with halo
            int cx = p->x1 + (int)(p->scale * s->cone_off * ROAD_W * W / 2);
            int h = (int)(620 * p->scale * H / 2); if (h > 96) h = 96;
            if (h >= 6) {
                ellipse(cx, p->y1 - h/2, h/2, h/2, s->power==1?C(255,205,60):s->power==2?C(80,220,130):C(90,170,255));
                ellipse(cx, p->y1 - h/2, h/3, h/3, C(255,255,240));
                if (h > 34) draw_text_c(cx, p->y1 - h/2 - 7, s->power==1?"G":s->power==2?"S":"M", 2, C(30,50,30));
            }
        }
        if (state == ST_RACE && best_trail_ms[trail_idx] > 0) { // ghost pace cart
            int ghost_seg = (int)(finish_seg * race_time * 1000.0f / best_trail_ms[trail_idx]);
            if (p->seg == ghost_seg && ghost_seg > (int)(position / SEG_LEN) + 2) {
                int gh = (int)(900 * p->scale * H / 2); if (gh > 110) gh = 110;
                if (gh > 10) {
                    ellipse(p->x1, p->y1 - gh/3, gh/2, gh/3, C(190,225,255));
                    ellipse(p->x1, p->y1 - gh*2/3, gh/4, gh/4, C(230,245,255));
                    if (gh > 44) draw_text_c(p->x1, p->y1 - gh - 14, "GHOST", 2, C(210,240,255));
                }
            }
        }
        if (s->cone && !s->taken) {
            int cx = p->x1 + (int)(p->scale * s->cone_off * ROAD_W * W / 2);
            int h = (int)(560 * p->scale * H / 2);
            if (h >= 3 && p->y1 - h < p->clip + h) draw_cone(cx, p->y1, h > 90 ? 90 : h, t + p->seg);
        }
        if (s->spr_type != SPR_NONE) {
            int cx = p->x1 + (int)(p->scale * s->spr_off * ROAD_W * W / 2);
            float world_h = s->spr_type == SPR_TREE ? 3100 : s->spr_type == SPR_ROCK ? 760 : 1150;
            int h = (int)(world_h * p->scale * H / 2);
            if (h < 3) continue;
            if (p->y1 - h * 0.85f > p->clip) continue; // hidden behind crest
            if (s->spr_type == SPR_TREE) draw_tree(cx, p->y1, h > 460 ? 460 : h, p->seg & 1);
            else if (s->spr_type == SPR_ROCK) draw_rock(cx, p->y1, h > 160 ? 160 : h);
            else {
                float ahead_curve = track[p->seg + 12 < nseg ? p->seg + 12 : p->seg].curve;
                draw_sign(cx, p->y1, h > 200 ? 200 : h, ahead_curve >= 0 ? 1 : -1);
            }
        }
    }
}

static void draw_weather(float t) { // improvement 7: snow / rain / canyon dust
    if (trail_idx == 0) return;
    for (int i = 0; i < 54; i++) {
        int x = (i * 67 + (int)(t * (trail_idx==1?90:36)) + i*i) % 380 - 10;
        int y = (i * 43 + (int)(t * (trail_idx==2?95:210))) % 370 - 5;
        if (trail_idx == 2) ellipse(x, y, 2, 2, C(255,255,255));
        else if (trail_idx == 3) thick_line(x, y, x - 3, y + 11, 1, C(150,190,235));
        else ellipse(x, y, 2, 1, C(238,190,130));
    }
    if (trail_idx == 3) { // headlight wash
        tri(112, 356, 248, 356, 180, 218, C(70,72,52));
    }
}
// ---------- HUD / overlays ----------
static int touch_x = -1, touch_y = -1;
static float aud_hold_progress; // 0..1 while top-center hold registers
static int settings_open;
static void panel(int x, int y, int w, int h);
static void draw_gear(int cx, int cy) {
    for (int i = 0; i < 8; i++) {
        float a = i * 0.785398f;
        ellipse(cx + (int)(cosf(a) * 15), cy + (int)(sinf(a) * 15), 5, 5, C(230, 230, 235));
    }
    ellipse(cx, cy, 15, 15, C(230, 230, 235));
    ellipse(cx, cy, 10, 10, C(40, 44, 52));
    ellipse(cx, cy, 5, 5, C(230, 230, 235));
}
static void draw_settings(void) {
    char buf[32];
    panel(40, 34, 280, 300);
    draw_text_c(180, 56, "SETTINGS", 3, C(255, 224, 90));
    draw_text_c(180, 84, "VOLUME", 2, C(255, 255, 255));
    ellipse(88, 112, 26, 20, C(52, 52, 60)); draw_text_c(88, 104, "-", 3, C(255,255,255));
    ellipse(272, 112, 26, 20, C(52, 52, 60)); draw_text_c(272, 104, "+", 3, C(255,255,255));
    rect(122, 104, 116, 16, C(30, 30, 36));
    rect(122, 104, 116 * aud_vol_pct / 100, 16, C(90, 220, 110));
    snprintf(buf, sizeof(buf), "%d%%", aud_vol_pct);
    draw_text_c(180, 124, buf, 2, C(255, 224, 130));
    ellipse(180, 154, 96, 18, C(52, 52, 60));
    draw_text_c(180, 146, aud_mode == 0 ? "MUSIC + SFX" : aud_mode == 1 ? "SFX ONLY" : "MUTED",
                2, C(255, 224, 90));
    draw_text_c(180, 178, "BRIGHTNESS", 2, C(255, 255, 255));
    ellipse(88, 206, 26, 20, C(52, 52, 60)); draw_text_c(88, 198, "-", 3, C(255,255,255));
    ellipse(272, 206, 26, 20, C(52, 52, 60)); draw_text_c(272, 198, "+", 3, C(255,255,255));
    rect(122, 198, 116, 16, C(30, 30, 36));
    rect(122, 198, 116 * bright_pct / 100, 16, C(80, 200, 240));
    snprintf(buf, sizeof(buf), "%d%%", bright_pct);
    draw_text_c(180, 218, buf, 2, C(170, 230, 255));
    ellipse(108, 244, 62, 17, buzzer_on ? C(30, 70, 40) : C(52, 52, 60));
    snprintf(buf, sizeof(buf), "BUZZER %s", buzzer_on ? "ON" : "OFF");
    draw_text_c(108, 237, buf, 2, buzzer_on ? C(140, 255, 170) : C(200, 200, 200));
    ellipse(252, 244, 62, 17, C(70, 52, 20));
    draw_text_c(252, 237, "TONE TEST", 2, C(255, 200, 90));
    ellipse(108, 264, 62, 13, C(40, 44, 70));
    snprintf(buf, sizeof(buf), "NO BT ON M5");
    draw_text_c(108, 257, buf, 2, C(150, 210, 255));
    ellipse(252, 264, 62, 13, C(90, 40, 30));
    draw_text_c(252, 257, "LAUNCHER", 2, C(255, 190, 150));
    ellipse(180, 290, 118, 13, C(34, 58, 44)); // accessibility preset
    { const char *pn[] = {"STEER NORMAL","STEER SENSITIVE","STEER GENTLE","STEER INVERTED","CALM / LOW SHAKE"};
      draw_text_c(180, 283, pn[access_preset], 2, C(170, 255, 190)); }
    draw_text_c(180, 312, "CLOSE", 2, C(255, 255, 255));
}

static int brake_touch, boost_touch, drift_touch;
static void draw_hud(float t) {
    float pct = speed / MAX_SPEED;
    // progress arc (left)
    float prog = finish_seg ? (float)(position / SEG_LEN) / finish_seg : 0;
    if (prog > 1) prog = 1;
    arc(180, 180, 167, 3.14159f - 0.85f, 3.14159f + 0.85f, 4, C(20, 40, 26));
    if (prog > 0.01f)
        arc(180, 180, 167, 3.14159f + 0.85f - 1.7f * prog, 3.14159f + 0.85f, 4, C(120, 230, 130));
    // speed arc (right), fills bottom->top
    arc(180, 180, 167, -0.85f, 0.85f, 4, C(20, 40, 26));
    if (pct > 0.01f) {
        uint16_t sc = pct < 0.75f ? C(90, 220, 110) : pct < 0.92f ? C(250, 200, 70) : C(245, 80, 60);
        arc(180, 180, 167, 0.85f - 1.7f * pct, 0.85f, 5, sc);
    }
    // boost arc (top)
    arc(180, 180, 167, -2.25f, -0.89f, 4, C(20, 40, 26));
    if (boost_meter > 0.01f)
        arc(180, 180, 167, -2.25f, -2.25f + 1.36f * boost_meter, 5,
            boost_touch ? C(255, 170, 50) : C(80, 200, 240));
    // timer top center
    char buf[32];
    int ms = (int)(race_time * 1000);
    snprintf(buf, sizeof(buf), "%d:%02d.%d", ms / 60000, (ms / 1000) % 60, (ms / 100) % 10);
    draw_text_c(180, 30, buf, 3, C(255, 255, 255));
    // pinecones top-left
    draw_cone(66, 74, 30, t);
    snprintf(buf, sizeof(buf), "%d", cones);
    draw_text(84, 48, buf, 3, C(255, 224, 130));
    // speed number right
    snprintf(buf, sizeof(buf), "%d", (int)(pct * 124));
    draw_text(292, 158, buf, 3, C(255, 255, 255));
    draw_text(298, 182, "KMH", 2, C(200, 230, 200));
    // combo / score / status (improvements 3,4,6)
    if (combo > 1) { snprintf(buf,sizeof(buf),"COMBO X%d",combo); draw_text_c(180,58,buf,2,C(255,210,80)); }
    snprintf(buf,sizeof(buf),"%d PTS",score_pts); draw_text_c(180,76,buf, 2,C(220,245,220));
    if (shield_on) draw_text_c(66,104,"SHIELD", 2,C(120,255,170));
    if (magnet_t > 0) draw_text_c(294,104,"MAGNET", 2,C(140,210,255));
    if (banner_t > 0) { panel(72,96,216,42); draw_text_c(180,108,banner_text,2,C(255,230,120)); }
    // drift pill center-bottom
    ellipse(180, 318, 38, 17, drift_charge > 0.05f ? C(120,70,180) : C(30,30,36));
    draw_text_c(180, 311, "DRF", 2, C(255,255,255));
    if (drift_charge > 0.02f) arc(180,318,34,3.14f,3.14f+3.14f*drift_charge,3,C(220,160,255));
    // touch zones
    ellipse(66, 298, 42, 24, brake_touch ? C(230, 60, 50) : C(30, 30, 36));
    ellipse(66, 298, 38, 20, brake_touch ? C(250, 90, 70) : C(52, 52, 60));
    draw_text_c(66, 290, "BRK", 2, C(255, 255, 255));
    ellipse(294, 298, 42, 24, boost_touch ? C(255, 160, 40) : C(30, 30, 36));
    ellipse(294, 298, 38, 20, boost_touch ? C(255, 190, 80) : C(52, 52, 60));
    draw_text_c(294, 290, "BST", 2, C(255, 255, 255));
    (void)t;
}
static void panel(int x, int y, int w, int h) {
    rect(x + 8, y, w - 16, h, C(16, 34, 24));
    rect(x, y + 8, w, h - 16, C(16, 34, 24));
    ellipse(x + 8, y + 8, 8, 8, C(16, 34, 24));
    ellipse(x + w - 8, y + 8, 8, 8, C(16, 34, 24));
    ellipse(x + 8, y + h - 8, 8, 8, C(16, 34, 24));
    ellipse(x + w - 8, y + h - 8, 8, 8, C(16, 34, 24));
    rect(x + 8, y, w - 16, 3, C(90, 200, 110));
}
static void draw_overlays(float t) {
    char buf[48];
    if (state == ST_TITLE) {
        draw_cone(180, 92, 54, t);
        draw_text_c(180, 104, "ELF", 5, C(255, 224, 90));
        draw_text_c(180, 146, "OFFROAD", 5, C(255, 255, 255));
        draw_text_c(180, 196, "KNOB EDITION", 2, C(170, 240, 180));
        snprintf(buf,sizeof(buf),"< %s >",TRAILS[trail_idx].name);
        draw_text_c(180, 226, buf, 2, C(255, 230, 120));
        if (((int)(t * 1.6f)) & 1)
            draw_text_c(180, 250, "KNOB TRAIL - TAP RACE", 2, C(255, 255, 255));
        { int bm = best_trail_ms[trail_idx];
          if (bm > 0) { snprintf(buf,sizeof(buf),"TRAIL BEST %d:%02d.%d",bm/60000,(bm/1000)%60,(bm/100)%10); draw_text_c(180,274,buf,2,C(255,224,130)); }
          else draw_text_c(180,274,"NO TRAIL BEST YET",2,C(255,224,130)); }
        snprintf(buf,sizeof(buf),"LV %d  XP %d  CONES %d",1+xp_total/500,xp_total,total_cones_life);
        draw_text_c(180, 296, buf, 2, C(210, 235, 210));
        draw_text_c(180, 314, "BRK LEFT  DRF CENTER  BST RIGHT", 1, C(210, 235, 210));
        draw_text_c(180, 330, "GEAR SETTINGS  HOLD TOP AUDIO", 1, C(210, 235, 210));
    } else if (state == ST_COUNTDOWN) {
        int n = (int)ceilf(countdown_t);
        // start lights
        for (int i = 0; i < 3; i++) {
            uint16_t c = (3 - i) >= n && n > 0 ? C(240, 60, 50) : C(50, 50, 56);
            if (n <= 0) c = C(70, 230, 100);
            ellipse(140 + i * 40, 84, 15, 15, C(20, 20, 24));
            ellipse(140 + i * 40, 84, 12, 12, c);
        }
        if (n > 0) {
            snprintf(buf, sizeof(buf), "%d", n);
            draw_text_c(180, 116, buf, 8, C(255, 255, 255));
        }
    } else if (state == ST_RACE && countdown_t > -0.9f) {
        draw_text_c(180, 120, "GO!", 7, C(110, 255, 130));
    } else if (state == ST_FINISH) {
        panel(52, 86, 256, 176);
        draw_text_c(180, 102, "FINISH!", 4, C(255, 224, 90));
        int ms = (int)(finish_time * 1000);
        snprintf(buf, sizeof(buf), "TIME %d:%02d.%d", ms / 60000, (ms / 1000) % 60, (ms / 100) % 10);
        draw_text_c(180, 146, buf, 3, C(255, 255, 255));
        draw_cone(118, 196, 34, t);
        snprintf(buf, sizeof(buf), "X %d", cones);
        draw_text(140, 172, buf, 3, C(255, 224, 130));
        if (best_ms > 0) {
            snprintf(buf, sizeof(buf), "BEST %d:%02d.%d", best_ms / 60000,
                     (best_ms / 1000) % 60, (best_ms / 100) % 10);
            draw_text_c(180, 206, buf, 2, C(170, 240, 180));
        }
        snprintf(buf,sizeof(buf),"%d PTS  NEAR %d  COMBO %d",score_pts,near_misses,combo_best);
        draw_text_c(180, 228, buf, 2, C(220,245,220));
        if (((int)(t * 1.6f)) & 1)
            draw_text_c(180, 244, "TAP RACE - KNOB TRAIL", 2, C(255, 255, 255));
    }
}

// ---------- knob launcher hooks (OTA slot) ----------
#ifndef ELF_HOST
// ElfOffRoad runs from an OTA slot; the launcher lives in factory.
// Rollback is ON: mark valid after first title frame (frame loop),
// touch held at boot escapes to launcher, settings LAUNCHER returns.
static void goto_launcher(void) {
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run && run->subtype == ESP_PARTITION_SUBTYPE_APP_FACTORY) {
        printf("LAUNCHER already running factory, staying\n");
        return;
    }
    const esp_partition_t *f = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (f && esp_ota_set_boot_partition(f) == ESP_OK) {
        printf("LAUNCHER boot=factory, restarting\n");
        esp_restart();
    }
    printf("LAUNCHER no factory partition / set_boot failed, staying\n");
}
// Touch held continuously ~500ms from the first sample after I2C init
// = escape to launcher. Normal boot (no touch) returns immediately;
// a brief touch that releases inside the window also boots normally.
static void launcher_escape_check(void) {
    int tx = -1, ty = -1;
    if (!m5_button_down() && !touch_read(&tx, &ty)) return;
    printf("LAUNCHER escape: button/touch down at boot, hold to return to launcher...\n");
    int down_polls = 0, misses = 0;
    while (down_polls < 30) { // 30 x 20ms = 600ms sustained hold
        vTaskDelay(pdMS_TO_TICKS(20));
        if (m5_button_down() || touch_read(&tx, &ty)) { down_polls++; misses = 0; }
        else if (++misses > 2) {
            printf("LAUNCHER escape: released, staying in game\n");
            return;
        }
    }
    printf("LAUNCHER escape: held at boot, returning to launcher\n");
    goto_launcher();
}
// Shared settings (NVS "knob", launcher-owned): read at boot over the
// elfknob values, write back on every settings save. Bests and the BT
// peer stay in "elfknob", untouched.
static void load_knob_shared(void) {
    nvs_handle_t h;
    if (nvs_open("m5_knob", NVS_READONLY, &h) == ESP_OK) {
        int32_t v;
        if (nvs_get_i32(h, "vol", &v) == ESP_OK && v >= 0 && v <= 100) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK && v >= 0 && v <= 2) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK && (v == 0 || v == 1)) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK && v >= 20 && v <= 100) bright_pct = v;
        nvs_close(h);
        printf("KNOB shared vol=%d mode=%d buzz=%d bright=%d\n",
               aud_vol_pct, aud_mode, buzzer_on, bright_pct);
    } else {
        printf("KNOB shared none, keeping elfknob settings\n");
    }
}
static void save_knob_shared(void) {
    nvs_handle_t h;
    if (nvs_open("m5_knob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_commit(h);
        nvs_close(h);
    }
}

// ---------- NVS bests ----------
static void load_bests(void) {
    nvs_handle_t h;
    if (nvs_open("m5_elfknob", NVS_READONLY, &h) == ESP_OK) {
        int32_t v;
        if (nvs_get_i32(h, "best_ms", &v) == ESP_OK) best_ms = v;
        if (nvs_get_i32(h, "best_cones", &v) == ESP_OK) best_cones = v;
        if (nvs_get_i32(h, "trail", &v) == ESP_OK && v >= 0 && v < 4) trail_idx = v;
        if (nvs_get_i32(h, "xp", &v) == ESP_OK && v >= 0) xp_total = v;
        if (nvs_get_i32(h, "tcones", &v) == ESP_OK && v >= 0) total_cones_life = v;
        if (nvs_get_i32(h, "traces", &v) == ESP_OK && v >= 0) total_races_life = v;
        if (nvs_get_i32(h, "access", &v) == ESP_OK && v >= 0 && v < 5) access_preset = v;
        for (int i = 0; i < 4; i++) { char k[12];
            snprintf(k,sizeof(k),"bt%d",i); if (nvs_get_i32(h,k,&v)==ESP_OK) best_trail_ms[i]=v;
            snprintf(k,sizeof(k),"bc%d",i); if (nvs_get_i32(h,k,&v)==ESP_OK) best_trail_cones[i]=v; }
        if (!best_trail_ms[0] && best_ms) { best_trail_ms[0]=best_ms; best_trail_cones[0]=best_cones; }
        nvs_close(h);
    }
    printf("BESTS ms=%d cones=%d\n", best_ms, best_cones);
}
static void save_bests(void) {
    nvs_handle_t h;
    if (nvs_open("m5_elfknob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "best_ms", best_ms);
        nvs_set_i32(h, "best_cones", best_cones);
        nvs_set_i32(h, "trail", trail_idx);
        nvs_set_i32(h, "xp", xp_total);
        nvs_set_i32(h, "tcones", total_cones_life);
        nvs_set_i32(h, "traces", total_races_life);
        nvs_set_i32(h, "access", access_preset);
        for (int i = 0; i < 4; i++) { char k[12];
            snprintf(k,sizeof(k),"bt%d",i); nvs_set_i32(h,k,best_trail_ms[i]);
            snprintf(k,sizeof(k),"bc%d",i); nvs_set_i32(h,k,best_trail_cones[i]); }
        nvs_commit(h);
        nvs_close(h);
    }
}

static void load_audio_mode(void) {
    nvs_handle_t h;
    if (nvs_open("m5_elfknob", NVS_READONLY, &h) == ESP_OK) {
        int32_t v;
        if (nvs_get_i32(h, "aud_mode", &v) == ESP_OK && v >= 0 && v <= 2) aud_mode = v;
        if (nvs_get_i32(h, "aud_vol", &v) == ESP_OK && v >= 0 && v <= 100) aud_vol_pct = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK && v >= 20 && v <= 100) bright_pct = v;
        if (nvs_get_i32(h, "buzzer", &v) == ESP_OK && (v == 0 || v == 1)) buzzer_on = v;
        int32_t ver = 0;
        nvs_get_i32(h, "aud_cfg_ver", &ver);
        if (ver < 2) { // migrate: force fixed jack config, buzzer default on
            aud_cfg = 1; buzzer_on = 1;
            printf("AUDIO cfg migration ver=%ld -> jack fixed, buzzer on\n", (long)ver);
        }
        nvs_close(h);
    }
    printf("AUDIO mode=%d vol=%d bright=%d jack=fixed buzzer=%d\n",
           aud_mode, aud_vol_pct, bright_pct, buzzer_on);
}
static void save_audio_mode(void) {
    nvs_handle_t h;
    if (nvs_open("m5_elfknob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "aud_mode", aud_mode);
        nvs_set_i32(h, "aud_vol", aud_vol_pct);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_set_i32(h, "aud_cfg", 1);
        nvs_set_i32(h, "aud_cfg_ver", 2);
        nvs_set_i32(h, "buzzer", buzzer_on);
        nvs_commit(h);
        nvs_close(h);
    }
    save_knob_shared(); // mirror to launcher-shared "knob" namespace
}

#else
static void goto_launcher(void) {}
static void launcher_escape_check(void) {}
static void load_knob_shared(void) {}
static void save_knob_shared(void) {}
static void load_bests(void) {}
static void save_bests(void) {}
static void load_audio_mode(void) {}
static void save_audio_mode(void) {}
#endif
static void start_race(void) {
    uint32_t seed = TRAILS[trail_idx].seed;
    run_count++;
    build_track(seed);
    position = 0; player_x = 0; speed = 0; steer = 0;
    boost_meter = 0.5f; cones = 0; race_time = 0; shake_t = 0;
    score_pts = 0; combo = 0; combo_best = 0; combo_t = 0; near_misses = 0;
    checkpoints_hit = 0; last_checkpoint = 0; banner_t = 0; magnet_t = 0;
    drift_charge = 0; drift_boost_t = 0; shield_on = 0;
    countdown_t = 3.999f; countdown_last = 4;
    state = ST_COUNTDOWN;
    aud_state = 1; aud_speed_pct = 0;
    printf("RACE start run=%d seed=%lu\n", run_count, (unsigned long)seed);
}

#ifndef ELF_HOST
void app_main(void) {
    m5_power_hold();
    printf("\n=== ElfOffRoad Knob driving slice ===\n");
    printf("Controls: knob=steer, touch bottom-left=BRK, bottom-right=BST, auto-throttle, hold top-center touch=audio mode\n");
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // do not erase user data silently; bests just won't persist
        printf("NVS init issue %s (bests disabled)\n", esp_err_to_name(nvs_err));
    } else { load_bests(); load_audio_mode(); load_knob_shared(); }

    trans_done = xSemaphoreCreateBinary();
    xSemaphoreGive(trans_done);
    fb[0] = heap_caps_malloc(FBW * FBH * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    fb[1] = fb[0]; // single 240x240 buffer (no PSRAM); push is synchronous
    printf("Framebuffer %p (single) heap_int_free=%u\n", fb[0],
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    lcd_init();
    i2c_init();
    launcher_escape_check(); // touch held at boot -> launcher
    haptic(1, 0);
    encoder_init();
    buzzer_init();
    if (aud_mode < 2) buzzer_trigger(BZ_BOOT, 0); // puck chirps at boot
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);

    build_track(TRAILS[trail_idx].seed);
    state = ST_TITLE;
    aud_state = 0;

    int cur = 0;
    int64_t last_us = esp_timer_get_time();
    int64_t stat_us = last_us;
    int frames = 0;
    double frame_ms_sum = 0, frame_ms_max = 0;
    int prev_touch = 0;
    float state_t = 0;
    float rumble_t = 0;
    while (1) {
        int64_t frame_start = esp_timer_get_time();
        float dt = (frame_start - last_us) / 1e6f;
        last_us = frame_start;
        if (dt > 0.05f) dt = 0.05f;
        if (dt <= 0) dt = 0.001f;
        float t = frame_start / 1e6f;
        state_t += dt;

        int detents = encoder_poll((uint32_t)(frame_start / 1000));
        bool touching = touch_read(&touch_x, &touch_y);
        int touch_edge = touching && !prev_touch;
        prev_touch = touching;
        brake_touch = touching && touch_x < 132 && touch_y > 235;
        boost_touch = touching && touch_x > 228 && touch_y > 235;
        drift_touch = touching && touch_x >= 132 && touch_x <= 228 && touch_y > 272;
        if (touch_edge) printf("TOUCH x=%d y=%d state=%d\n", touch_x, touch_y, state);
        // Audio mode gesture: hold top-center (timer zone) 800ms.
        // Device has no buttons (power switch only); BOOT pad unreachable.
        static float hold_start = -1.0f;
        static int hold_fired = 0, hold_suppress_start = 0;
        int in_audio_zone = touching && !settings_open && touch_x >= 110 && touch_x <= 250 && touch_y < 75;
        if (touch_edge) hold_suppress_start = in_audio_zone;
        if (!touching) { hold_start = -1.0f; hold_fired = 0; hold_suppress_start = 0; aud_hold_progress = 0; }
        else if (in_audio_zone && !hold_fired) {
            if (hold_start < 0) hold_start = t;
            aud_hold_progress = (t - hold_start) / 0.8f;
            if (aud_hold_progress >= 1.0f) {
                hold_fired = 1; hold_start = -1.0f; aud_hold_progress = 0;
                aud_mode = (aud_mode + 1) % 3;
                save_audio_mode();
                aud_osd_text = aud_mode == 0 ? "MUSIC + SFX"
                             : aud_mode == 1 ? "SFX ONLY" : "MUTED";
                aud_osd_sub = ""; aud_osd_until = t + 1.6f;
                if (aud_mode < 2) aud_tick++;
                buzzer_trigger(BZ_TICK, 0);
                haptic(1, 0);
                printf("AUDIO mode=%d via touch-hold\n", aud_mode);
            }
        } else { hold_start = -1.0f; aud_hold_progress = 0; }
        int touch_start_edge = touch_edge && !hold_suppress_start;
        // Settings gear (top-right) + panel. Opening pauses the game.
        int gear_tap = touch_edge && !settings_open && touch_x >= 262 && touch_y <= 96;
        if (gear_tap) {
            settings_open = 1; aud_settings_open = 1; touch_start_edge = 0;
            aud_boosting = aud_offroad = aud_braking = 0; aud_speed_pct = 0.12f;
            buzzer_trigger(BZ_TICK, 0);
            haptic(1, 0); printf("SETTINGS open state=%d\n", state);
        } else if (settings_open) {
            touch_start_edge = 0;
            if (detents != 0) { // knob = volume while panel up
                aud_vol_pct += detents * 10;
                if (aud_vol_pct > 100) aud_vol_pct = 100;
                if (aud_vol_pct < 0) aud_vol_pct = 0;
                if (aud_mode < 2) aud_tick++;
                buzzer_trigger(BZ_VOL, aud_vol_pct);
                haptic(24, 0);
                printf("SETTINGS volume=%d via knob\n", aud_vol_pct);
            }
            if (touch_edge) {
                int x = touch_x, y = touch_y, acted = 1;
                if (x < 40 || x > 320 || y < 34 || y > 326 || (y > 304 && x > 120 && x < 240)) {
                    settings_open = 0; aud_settings_open = 0; save_audio_mode();
                    printf("SETTINGS close vol=%d mode=%d bright=%d\n", aud_vol_pct, aud_mode, bright_pct);
                } else if (y > 86 && y < 136 && x < 122) {
                    aud_vol_pct = aud_vol_pct >= 10 ? aud_vol_pct - 10 : 0;
                    if (aud_mode < 2) aud_tick++;
                    buzzer_trigger(BZ_VOL, aud_vol_pct);
                    haptic(24, 0);
                    printf("SETTINGS volume=%d\n", aud_vol_pct);
                } else if (y > 86 && y < 136 && x > 238) {
                    aud_vol_pct = aud_vol_pct <= 90 ? aud_vol_pct + 10 : 100;
                    if (aud_mode < 2) aud_tick++;
                    buzzer_trigger(BZ_VOL, aud_vol_pct);
                    haptic(24, 0);
                    printf("SETTINGS volume=%d\n", aud_vol_pct);
                } else if (y > 136 && y < 172) {
                    aud_mode = (aud_mode + 1) % 3;
                    if (aud_mode < 2) aud_tick++;
                    haptic(1, 0);
                    printf("AUDIO mode=%d via settings\n", aud_mode);
                } else if (y > 182 && y < 230 && x < 122) {
                    bright_pct = bright_pct >= 30 ? bright_pct - 10 : 20;
                    m5_set_brightness(bright_pct);
                    haptic(24, 0); printf("SETTINGS bright=%d\n", bright_pct);
                } else if (y > 182 && y < 230 && x > 238) {
                    bright_pct = bright_pct <= 90 ? bright_pct + 10 : 100;
                    m5_set_brightness(bright_pct);
                    haptic(24, 0); printf("SETTINGS bright=%d\n", bright_pct);
                } else if (y > 226 && y <= 262 && x < 180) { // BUZZER toggle
                    buzzer_on = !buzzer_on;
                    if (buzzer_on) buzzer_trigger(BZ_VOL, aud_vol_pct);
                    haptic(1, 0);
                    printf("SETTINGS buzzer=%d\n", buzzer_on);
                } else if (y > 278 && y <= 302) { // accessibility preset cycle
                    access_preset = (access_preset + 1) % 5; save_bests();
                    haptic(24, 0); printf("SETTINGS access=%d\n", access_preset);
                } else if (y > 250 && y <= 278 && x >= 180) { // LAUNCHER
                    save_audio_mode();
                    haptic(1, 0);
                    printf("SETTINGS launcher tap\n");
                    goto_launcher();
                } else if (y > 250 && y <= 278 && x < 180) { // no BT on M5Dial
                    aud_osd_text = "NO BLUETOOTH";
                    aud_osd_sub = "M5DIAL BUZZER AUDIO";
                    aud_osd_until = t + 1.6f;
                    buzzer_trigger(BZ_TICK, 0);
                } else if (y > 226 && y <= 262 && x >= 180) { // TONE TEST arpeggio
                    aud_test_req++;
                    buzzer_trigger(BZ_BOOT, 0);
                    aud_osd_text = "TONE TEST";
                    aud_osd_sub = "BUZZER PWM";
                    aud_osd_until = t + 2.4f;
                    haptic(1, 0);
                    printf("AUDIO TONE TEST tap\n");
                } else acted = 0;
                if (acted && settings_open) save_audio_mode();
            }
        }
        {   // BOOT tap: music+SFX -> SFX only -> mute (persisted)
            static int boot_prev = 1, boot_stable = 1, boot_count = 0;
            int boot_now = m5_button_down() ? 0 : 1; // M5Dial screen button GPIO42
            if (boot_now == boot_stable) boot_count = 0;
            else if (++boot_count >= 2) { // ~2 frames stable = debounce
                boot_stable = boot_now; boot_count = 0;
                if (boot_stable == 0 && boot_prev == 1) {
                    aud_mode = (aud_mode + 1) % 3;
                    save_audio_mode();
                    aud_osd_text = aud_mode == 0 ? "MUSIC + SFX"
                                 : aud_mode == 1 ? "SFX ONLY" : "MUTED";
                    aud_osd_sub = ""; aud_osd_until = t + 1.6f;
                    if (aud_mode < 2) aud_tick++;
                    printf("AUDIO mode=%d via button\n", aud_mode);
                }
                boot_prev = boot_stable;
            }
        }

        int base_seg = (int)(position / SEG_LEN);
        if (base_seg < 0) base_seg = 0;
        if (base_seg >= nseg - 2) base_seg = nseg - 3;
        float curve = track[base_seg].curve;
        float speed_pct = speed / MAX_SPEED;
        int boosting = 0;
        float bounce = 0.25f + speed_pct * 0.5f;

        if (!settings_open) switch (state) {
        case ST_TITLE: {
            aud_state = 0; aud_speed_pct = 0.12f;
            aud_boosting = aud_offroad = aud_braking = 0;
            speed = CRUISE_SPEED * 0.45f;
            position += speed * dt;
            if (base_seg > 650) position = 0;
            player_x = sinf(t * 0.45f) * 0.38f;
            steer = cosf(t * 0.45f) * 0.5f;
            sky_scroll -= curve * dt * 14;
            if (detents != 0) {
                trail_idx = (trail_idx + (detents > 0 ? 1 : 3)) & 3;
                build_track(TRAILS[trail_idx].seed); position = 0; save_bests();
                aud_tick++; buzzer_trigger(BZ_TICK, 0); haptic(24, 0);
                printf("TRAIL select=%d %s\n", trail_idx, TRAILS[trail_idx].name);
            }
            if (touch_start_edge) { start_race(); state_t = 0; }
            break;
        }
        case ST_COUNTDOWN: {
            aud_state = 1; aud_boosting = aud_offroad = aud_braking = 0;
            aud_speed_pct = 0.25f + 0.18f * sinf(t * 9);
            steer += detents * (access_preset==1?0.24f:access_preset==2?0.11f:0.17f) * (access_preset==3?-1.0f:1.0f);
            if (steer > 1) steer = 1;
            if (steer < -1) steer = -1;
            steer *= expf(-1.7f * dt);
            countdown_t -= dt;
            int n = (int)ceilf(countdown_t);
            if (n != countdown_last && n >= 0) {
                countdown_last = n;
                aud_beep_go = (n == 0); aud_beep_seq++;
                buzzer_trigger(n == 0 ? BZ_COUNT_GO : BZ_COUNT_LO, 0);
                haptic(n == 0 ? 1 : 24, 0);
                printf("COUNTDOWN %d\n", n);
            }
            if (countdown_t <= 0) {
                state = ST_RACE; state_t = 0;
                aud_state = 2;
                printf("GO\n");
            }
            break;
        }
        case ST_RACE: {
            aud_state = 2;
            race_time += dt;
            if (combo_t > 0) { combo_t -= dt; if (combo_t <= 0) combo = 0; }
            if (banner_t > 0) banner_t -= dt;
            if (magnet_t > 0) magnet_t -= dt;
            if (drift_boost_t > 0) drift_boost_t -= dt;
            if (countdown_t > -1.0f) countdown_t -= dt; // GO! flash timer
            // steering from knob detents + auto-center decay
            if (detents) {
                steer += detents * (access_preset==1?0.24f:access_preset==2?0.11f:0.17f) * (access_preset==3?-1.0f:1.0f);
                if (steer > 1) steer = 1;
                if (steer < -1) steer = -1;
                haptic(24, 70);
            }
            steer *= expf(-1.55f * dt);
            // speed model: auto-throttle to cruise
            int offroad = fabsf(player_x) > 1.02f;
            if (brake_touch) {
                speed -= MAX_SPEED * 0.95f * dt;
            } else if ((boost_touch || drift_boost_t > 0) && boost_meter > 0.01f && !offroad) {
                speed += MAX_SPEED * 0.55f * dt;
                boost_meter -= 0.34f * dt;
                boosting = speed > CRUISE_SPEED * 1.02f;
            } else if (speed < CRUISE_SPEED) {
                speed += MAX_SPEED * 0.30f * dt;
                if (speed > CRUISE_SPEED && !boost_touch) speed = CRUISE_SPEED;
            } else {
                speed -= MAX_SPEED * 0.16f * dt; // bleed boost speed
            }
            if (offroad && speed > OFFROAD_LIMIT) {
                speed -= MAX_SPEED * 0.85f * dt;
                if (speed < OFFROAD_LIMIT) speed = OFFROAD_LIMIT;
            }
            if (speed < 0) speed = 0;
            if (speed > MAX_SPEED) speed = MAX_SPEED;
            if (boost_meter < 0) boost_meter = 0;
            if (boost_meter > 1) boost_meter = 1;
            speed_pct = speed / MAX_SPEED;
            aud_speed_pct = speed_pct;
            { static int prev_boosting_g; if (boosting && !prev_boosting_g) buzzer_trigger(BZ_BOOST, 0); prev_boosting_g = boosting; }
            aud_boosting = boosting; aud_offroad = offroad;
            aud_braking = brake_touch && speed_pct > 0.25f;
            // lateral: steering + centrifugal push
            float dx = dt * 2.1f * (0.30f + 0.70f * speed_pct);
            int drifting = drift_touch && fabsf(steer) > 0.32f && speed_pct > 0.35f && !offroad;
            if (drifting) {
                drift_charge += dt * 0.55f; if (drift_charge > 1) drift_charge = 1;
                dx *= 1.45f; bounce = 0.9f;
                if (((int)(race_time * 12)) & 1) spawn_dust(180, 350, 1, 0);
            } else if (drift_charge > 0.25f && !drift_touch) {
                boost_meter += drift_charge * 0.45f; drift_boost_t = drift_charge * 1.4f;
                score_pts += (int)(drift_charge * 120); drift_charge = 0;
                snprintf(banner_text,sizeof(banner_text),"DRIFT BOOST!"); banner_t = 1.1f;
                buzzer_trigger(BZ_BOOST, 0); haptic(1, 0);
            } else if (!drift_touch) drift_charge = 0;
            player_x += steer * dx;
            player_x -= dx * speed_pct * curve * 0.30f;
            if (player_x > 2.4f) player_x = 2.4f;
            if (player_x < -2.4f) player_x = -2.4f;
            position += speed * dt;
            { int cp = (int)(position / SEG_LEN) * 4 / (finish_seg ? finish_seg : 1);
              if (cp > last_checkpoint && cp < 4) {
                last_checkpoint = cp; checkpoints_hit++;
                float pace = best_trail_ms[trail_idx] ? best_trail_ms[trail_idx] / 1000.0f * cp / 4.0f : 0;
                if (pace > 0) snprintf(banner_text,sizeof(banner_text),"SPLIT %d  %+.1fs",cp,race_time-pace);
                else snprintf(banner_text,sizeof(banner_text),"CHECKPOINT %d/4",cp);
                banner_t = 1.6f; score_pts += 100 * cp;
                aud_ev_collect++; buzzer_trigger(BZ_COLLECT, 0); haptic(24, 0);
                printf("CHECKPOINT %d time=%.2f pace=%.2f\n",cp,race_time,pace);
              } }
            sky_scroll -= curve * speed_pct * dt * 26;
            bounce = offroad ? 1.6f : 0.25f + speed_pct * 0.55f;
            if (offroad && speed_pct > 0.08f) {
                spawn_dust(180, 348, 2, 0);
                rumble_t -= dt;
                if (rumble_t <= 0) { haptic(44, 0); rumble_t = 0.19f; }
            } else if (boosting) {
                spawn_dust(180, 350, 1, 0);
            }
            // segment events: cones + collisions
            int seg_now = (int)(position / SEG_LEN);
            for (int si = base_seg; si <= seg_now + 1 && si < nseg; si++) {
                seg_t *s = &track[si];
                float collect_r = magnet_t > 0 ? 0.78f : 0.40f;
                if (s->power && !s->taken && fabsf(player_x - s->cone_off) < collect_r) {
                    s->taken = 1;
                    if (s->power == 1) { boost_meter = 1; cones += 3; score_pts += 300; snprintf(banner_text,sizeof(banner_text),"GOLDEN CONE!"); }
                    else if (s->power == 2) { shield_on = 1; score_pts += 150; snprintf(banner_text,sizeof(banner_text),"SHIELD LEAF!"); }
                    else { magnet_t = 12; score_pts += 150; snprintf(banner_text,sizeof(banner_text),"MAGNET!"); }
                    banner_t = 1.4f; combo++; combo_t = 4; if (combo > combo_best) combo_best = combo;
                    aud_ev_collect++; buzzer_trigger(BZ_COLLECT, 0); haptic(1, 0);
                    printf("POWER type=%d seg=%d score=%d\n", s->power, si, score_pts);
                }
                if (s->cone && !s->taken && fabsf(player_x - s->cone_off) < collect_r) {
                    s->taken = 1; cones++;
                    combo++; combo_t = 4; if (combo > combo_best) combo_best = combo;
                    score_pts += 25 * (combo > 8 ? 8 : combo);
                    boost_meter += 0.09f;
                    aud_ev_collect++;
                    buzzer_trigger(BZ_COLLECT, 0);
                    haptic(24, 40);
                    printf("CONE total=%d seg=%d combo=%d score=%d\n", cones, si, combo, score_pts);
                }
                if (s->spr_type != SPR_NONE && !s->hit && speed_pct > 0.10f) {
                    float dist = fabsf(player_x - s->spr_off);
                    if (dist < 0.34f) {
                        s->hit = 1;
                        if (shield_on) {
                            shield_on = 0; speed *= 0.78f; shake_t = access_preset==4?0.08f:0.2f;
                            snprintf(banner_text,sizeof(banner_text),"SHIELD SAVE!"); banner_t = 1.2f;
                            printf("SHIELD SAVE seg=%d\n", si);
                        } else {
                            speed *= 0.32f; combo = 0;
                            shake_t = access_preset==4?0.1f:0.45f;
                            aud_thud = 1; buzzer_trigger(BZ_THUD, 0);
                        }
                        haptic(1, 0); spawn_dust(180, 340, 14, 0);
                        printf("HIT type=%d seg=%d off=%.2f px=%.2f\n", s->spr_type, si, s->spr_off, player_x);
                    } else if (dist < 0.64f && speed_pct > 0.45f && si <= seg_now) {
                        s->hit = 2; near_misses++; combo++; combo_t = 4;
                        if (combo > combo_best) combo_best = combo;
                        score_pts += 75 * (combo > 8 ? 8 : combo); boost_meter += 0.04f;
                        aud_tick++; haptic(24, 30);
                        printf("NEAR_MISS seg=%d total=%d combo=%d score=%d\n", si, near_misses, combo, score_pts);
                    }
                }
            }
            if (seg_now >= finish_seg) {
                state = ST_FINISH; state_t = 0;
                finish_time = race_time;
                aud_state = 3; aud_speed_pct = 0.2f;
                buzzer_trigger(BZ_FANFARE, 0);
                haptic(1, 0);
                int ms = (int)(finish_time * 1000);
                int new_best = 0;
                score_pts += 500 + checkpoints_hit * 100;
                int xp_gain = 40 + cones * 4 + near_misses * 6 + combo_best * 8;
                xp_total += xp_gain; total_cones_life += cones; total_races_life++;
                if (best_ms == 0 || ms < best_ms) { best_ms = ms; new_best = 1; }
                if (cones > best_cones) best_cones = cones;
                if (!best_trail_ms[trail_idx] || ms < best_trail_ms[trail_idx]) { best_trail_ms[trail_idx] = ms; new_best = 1; }
                if (cones > best_trail_cones[trail_idx]) best_trail_cones[trail_idx] = cones;
                save_bests();
                printf("FINISH trail=%s time=%.2fs cones=%d score=%d xp_gain=%d xp=%d best_ms=%d new_best=%d\n",
                       TRAILS[trail_idx].name, finish_time, cones, score_pts, xp_gain, xp_total, best_ms, new_best);
            }
            break;
        }
        case ST_FINISH: {
            aud_state = 3; aud_speed_pct = 0.15f;
            aud_boosting = aud_offroad = aud_braking = 0;
            speed -= MAX_SPEED * 0.4f * dt;
            if (speed < 0) speed = 0;
            position += speed * dt;
            steer *= expf(-2.0f * dt);
            if (state_t > 1.0f && detents != 0) {
                trail_idx = (trail_idx + (detents > 0 ? 1 : 3)) & 3;
                build_track(TRAILS[trail_idx].seed); position = 0; state = ST_TITLE; save_bests();
                aud_tick++; buzzer_trigger(BZ_TICK, 0);
            } else if (state_t > 1.0f && touch_start_edge) { start_race(); state_t = 0; }
            break;
        }
        }
        if (shake_t > 0) shake_t -= dt;

        // particles
        for (int i = 0; i < 64; i++) {
            particle_t *p = &parts[i];
            if (p->life > 0) {
                p->life -= dt;
                p->x += p->vx * dt - steer * 60 * dt;
                p->y += p->vy * dt;
                p->vy -= 30 * dt;
            }
        }

        if (aud_test_result != 0) aud_test_result = 0; // jack test done
        // render
        g_fb = fb[cur];
        render_scene(t);
        draw_weather(t);
        // dust behind cart
        for (int i = 0; i < 64; i++) {
            particle_t *p = &parts[i];
            if (p->life > 0) {
                int r = 3 + (int)((0.85f - p->life) * 9);
                ellipse((int)p->x, (int)p->y, r, r * 2 / 3,
                        p->life > 0.3f ? C(196, 168, 128) : C(170, 150, 118));
            }
        }
        int shake_x = shake_t > 0 && access_preset != 4 ? (int)((rndf() * 2 - 1) * 7 * shake_t * 2) : 0;
        int shake_y = shake_t > 0 && access_preset != 4 ? (int)((rndf() * 2 - 1) * 5 * shake_t * 2) : 0;
        if (state != ST_TITLE)
            draw_cart(180 + shake_x, 354 + shake_y, steer, bounce, t, boosting);
        else
            draw_cart(180, 354, steer, 0.4f, t, 0);
        if (state == ST_RACE || state == ST_COUNTDOWN || state == ST_FINISH)
            draw_hud(t);
        draw_overlays(t);
        if (!settings_open) draw_gear(296, 68);
        if (settings_open) draw_settings();
        if (aud_hold_progress > 0.02f) {
            panel(90, 40, 180, 44);
            draw_text_c(180, 48, "AUDIO", 2, C(255, 224, 90));
            rect(110, 70, 140, 6, C(52, 52, 60));
            rect(110, 70, (int)(140 * aud_hold_progress), 6, C(255, 224, 90));
        }
        if (t < aud_osd_until) {
            if (aud_osd_sub[0]) { // big two-line OSD (audio test)
                panel(20, 32, 320, 68);
                draw_text_c(180, 40, aud_osd_text, 3, C(255, 224, 90));
                draw_text_c(180, 68, aud_osd_sub, 2, C(255, 255, 255));
            } else {
                panel(90, 40, 180, 44);
                draw_text_c(180, 54, aud_osd_text, 2, C(255, 224, 90));
            }
        }
        if (touching && state == ST_RACE) // touch marker
            ellipse(touch_x, touch_y, 9, 9, C(255, 255, 255));

        // push with DMA overlap: wait previous, start this, render next meanwhile
        xSemaphoreTake(trans_done, portMAX_DELAY);
        lcd_push_async(fb[cur]);
        cur ^= 1;
        {   // rollback: first title frame pushed = healthy, mark valid once
            static int ota_marked;
            if (!ota_marked) {
                ota_marked = 1;
                esp_err_t e = esp_ota_mark_app_valid_cancel_rollback();
                printf("OTA mark_valid=%s state=%d\n", esp_err_to_name(e), state);
            }
        }

        // frame pacing to ~60fps
        int64_t elapsed = esp_timer_get_time() - frame_start;
        double ms = elapsed / 1000.0;
        frame_ms_sum += ms;
        if (ms > frame_ms_max) frame_ms_max = ms;
        { static float frame_ema = 12; frame_ema += (ms - frame_ema) * 0.04f;
          quality_level = frame_ema > 15.2f ? 0 : frame_ema > 13.8f ? 1 : 2; }
        frames++;
        if (frame_start - stat_us >= 1000000) {
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f state=%d trail=%d q=%d score=%d combo=%d shield=%d seg=%d/%d kmh=%d steer=%.2f px=%.2f cones=%d detents=%ld audio=%d aud_mode=%d aud_bar=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d buzzer=%d heap_int=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max, state, trail_idx, quality_level, score_pts, combo, shield_on,
                   (int)(position / SEG_LEN), finish_seg,
                   (int)(speed / MAX_SPEED * 124), steer, player_x, cones,
                   (long)detent_total, aud_ok, aud_mode, aud_music_bar, aud_underruns,
                   aud_peak_milli / 1000.0f, aud_wr_fail, buzzer_on,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
            aud_peak_milli = 0;
            frames = 0; frame_ms_sum = 0; frame_ms_max = 0;
            stat_us = frame_start;
        }
        if (elapsed < 15600) vTaskDelay(pdMS_TO_TICKS((15600 - elapsed) / 1000));
    }
}

#else
// ---------- host preview harness (240x240) ----------
static void write_ppm(const char *path) {
    FILE *f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", FBW, FBH);
    for (int i = 0; i < FBW * FBH; i++) {
        uint16_t v = swap16(g_fb[i]);
        int r = ((v >> 11) & 31) << 3, g = ((v >> 5) & 63) << 2, b = (v & 31) << 3;
        int x = i % FBW, y = i / FBW;
        float dx = x - 120.0f, dy = y - 120.0f;
        if (dx * dx + dy * dy > 119.0f * 119.0f) { r = g = b = 0; }
        fputc(r, f); fputc(g, f); fputc(b, f);
    }
    fclose(f);
    printf("wrote %s\n", path);
}
int main(void) {
    g_fb = malloc(FBW * FBH * 2);
    build_track(TRAILS[trail_idx].seed);
    state = ST_TITLE; aud_state = 0;
    position = SEG_LEN * 300; speed = CRUISE_SPEED * 0.45f; player_x = 0.2f; steer = 0.3f;
    render_scene(2.0f);
    draw_cart(180, 354, 0.3f, 0.4f, 2.0f, 0);
    draw_overlays(2.0f);
    write_ppm("elfoffroad-title.ppm");
    start_race();
    state = ST_RACE; countdown_t = 0;
    position = SEG_LEN * 500; speed = MAX_SPEED * 0.72f; race_time = 42.3f;
    cones = 17; score_pts = 1240; combo = 3; boost_meter = 0.6f;
    render_scene(5.0f);
    draw_cart(180, 354, steer, 0.5f, 5.0f, 1);
    draw_hud(5.0f);
    draw_overlays(5.0f);
    write_ppm("elfoffroad-race.ppm");
    printf("host render OK nseg=%d finish=%d\n", nseg, finish_seg);
    return 0;
}
#endif

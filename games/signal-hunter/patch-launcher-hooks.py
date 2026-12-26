import pathlib, shutil, sys, hashlib

ROOT = pathlib.Path(r"F:\Ai\signal-hunter-knob")
PROJ = ROOT / "proj"
TAG = "bak-prelauncher-20261225"

def backup(p):
    dst = p.with_name(p.name + "." + TAG)
    if dst.exists():
        print(f"BACKUP EXISTS (kept): {dst}")
    else:
        shutil.copy2(p, dst)
        print(f"BACKUP: {p} -> {dst} ({dst.stat().st_size}B)")

def patch(p, pairs):
    text = p.read_text(encoding="utf-8")
    orig = text
    for name, old, new in pairs:
        n = text.count(old)
        if n != 1:
            print(f"FAIL {p.name} [{name}]: found {n} occurrences, expected 1")
            sys.exit(1)
        text = text.replace(old, new)
        print(f"OK {p.name} [{name}]")
    if text != orig:
        p.write_text(text, encoding="utf-8", newline="")
    print(f"WROTE {p} {len(text)} chars")

# ---------- backups (copy-aside, nothing deleted) ----------
for p in [PROJ/"main"/"main.c", PROJ/"partitions.csv", PROJ/"sdkconfig",
          PROJ/"sdkconfig.defaults", ROOT/"README.md", ROOT/"build.log"]:
    if p.exists():
        backup(p)

# ---------- main.c ----------
main = PROJ/"main"/"main.c"
patch(main, [
("includes", '''#include "esp_ota_ops.h"
#include "esp_partition.h"''',
'''#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_err.h"'''),

("settings touch zones align to drawn rows", '''        if (touch_edge) {
            if (tx > 270 && ty > 100 && ty < 145) aud_vol_pct = clampf(aud_vol_pct + 10, 0, 100);
            else if (tx < 90 && ty > 100 && ty < 145) aud_vol_pct = clampf(aud_vol_pct - 10, 0, 100);
            else if (ty > 148 && ty < 178) aud_mode = (aud_mode + 1) % 3;
            else if (ty > 178 && ty < 204) buzzer_on = !buzzer_on;
            else if (ty > 204 && ty < 232) { gain_auto = !gain_auto; sdr_apply_settings(); }
            else if (ty > 232 && ty < 258) { // gain/ppm row: left gain- mid ppm cycle right gain+
                if (tx < 120) { gain_db = clampf(gain_db - 3, 0, 49); gain_auto = 0; }
                else if (tx > 240) { gain_db = clampf(gain_db + 3, 0, 49); gain_auto = 0; }
                else ppm_corr = ppm_corr >= 20 ? -20 : ppm_corr + 5;
                sdr_apply_settings();
            }
            else if (ty > 258 && ty < 284) { rate_idx = (rate_idx + 1) % 5; sample_rate = rate_opts[rate_idx]; sdr_apply_settings(); }
            else if (ty > 284 && ty < 308) return_to_launcher();
            else if (ty >= 308) { settings_open = 0; save_settings(); }''',
'''        if (touch_edge) {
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
            else if (ty >= 277) { settings_open = 0; save_settings(); }'''),

("load_nvs shared knob overlay", '''static void load_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("signalhunter", NVS_READONLY, &h) != ESP_OK) return;
    int32_t v;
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
    printf("NVS hi=%d cards=%d vol=%d rate=%u\\n", hi_score, card_count, aud_vol_pct, (unsigned)sample_rate);
}''',
'''static void load_nvs(void) {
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
    printf("NVS hi=%d cards=%d vol=%d mode=%d buzz=%d bright=%d gain=%.0f gauto=%d ppm=%+d rate=%u\\n",
           hi_score, card_count, aud_vol_pct, aud_mode, buzzer_on, bright_pct,
           gain_db, gain_auto, ppm_corr, (unsigned)sample_rate);
}'''),

("save_settings shared knob writeback", '''static void save_settings(void) {
    nvs_handle_t h;
    if (nvs_open("signalhunter", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "vol", aud_vol_pct); nvs_set_i32(h, "mode", aud_mode);
    nvs_set_i32(h, "buzz", buzzer_on); nvs_set_i32(h, "bright", bright_pct);
    nvs_set_i32(h, "gain", (int)(gain_db * 10)); nvs_set_i32(h, "gauto", gain_auto);
    nvs_set_i32(h, "ppm", ppm_corr); nvs_set_i32(h, "rate", rate_idx);
    nvs_commit(h); nvs_close(h);
}''',
'''static void save_settings(void) {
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
}'''),

("return_to_launcher + escape hatch", '''static void return_to_launcher(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *factory = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (factory && running && factory->address != running->address) {
        diag("LAUNCHER: boot factory + restart\\n");
        if (esp_ota_set_boot_partition(factory) == ESP_OK) esp_restart();
    }
    diag("LAUNCHER: no separate factory launcher partition (safe no-op)\\n");
    osd("NO LAUNCHER PARTITION", g_t);
}''',
'''static void return_to_launcher(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *factory = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (factory && running && factory->address != running->address) {
        save_settings(); // persist vol/mode/buzz/bright + gain/ppm before leaving
        diag("LAUNCHER: boot factory + restart\\n");
        if (esp_ota_set_boot_partition(factory) == ESP_OK) esp_restart();
        diag("LAUNCHER: set_boot_partition(factory) failed\\n");
        osd("LAUNCHER BOOT FAILED", g_t);
        return;
    }
    diag("LAUNCHER: no separate factory launcher partition (safe no-op)\\n");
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
        printf("LAUNCHER ESCAPE: touch held at boot -> boot factory + restart\\n");
        if (esp_ota_set_boot_partition(factory) == ESP_OK) esp_restart();
    }
}'''),

("app_main escape call", '''    lcd_init(); buzzer_init(); i2c_init(); encoder_init();''',
'''    lcd_init(); buzzer_init(); i2c_init();
    launcher_escape_if_touch_held(); // held touch at power-on -> launcher
    encoder_init();'''),

("mark-valid at title", '''    printf("TITLE attract hi=%d cards=%d\\n", hi_score, card_count);''',
'''    printf("TITLE attract hi=%d cards=%d\\n", hi_score, card_count);
    // Title reached = healthy: cancel OTA rollback so power-cycling in-game
    // stays in-game instead of returning to the launcher.
    printf("OTA mark-valid %s\\n",
           esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));'''),
])

# ---------- partitions.csv (exact shared map) ----------
part = PROJ/"partitions.csv"
part.write_text(
"""# Knob launcher shared partition table, 16MB flash.
# nvs @0x9000/0x6000 unchanged: hi-score/intel/settings survive.
# factory = launcher (1MB); games in 2MB OTA slots ota_0..ota_5.
# Name,     Type, SubType,  Offset,   Size,     Flags
nvs,        data, nvs,      0x9000,   0x6000,
phy_init,   data, phy,      0xf000,   0x1000,
otadata,    data, ota,      0x10000,  0x2000,
factory,    app,  factory,  0x20000,  0x100000,
ota_0,      app,  ota_0,    0x120000, 0x200000,
ota_1,      app,  ota_1,    0x320000, 0x200000,
ota_2,      app,  ota_2,    0x520000, 0x200000,
ota_3,      app,  ota_3,    0x720000, 0x200000,
ota_4,      app,  ota_4,    0x920000, 0x200000,
ota_5,      app,  ota_5,    0xB20000, 0x200000,
assets,     data, spiffs,   0xD20000, 0x2E0000,
""", encoding="utf-8", newline="")
print(f"WROTE {part}")

# ---------- sdkconfig.defaults ----------
patch(PROJ/"sdkconfig.defaults", [
("rollback default", 'CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"',
 'CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"\nCONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y'),
])

# ---------- sdkconfig (effective) ----------
patch(PROJ/"sdkconfig", [
("rollback on", "# CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE is not set",
 "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y"),
("app rollback on", "# CONFIG_APP_ROLLBACK_ENABLE is not set",
 "CONFIG_APP_ROLLBACK_ENABLE=y"),
])

# ---------- README sync ----------
readme = ROOT/"README.md"
try:
    text = readme.read_text(encoding="utf-8")
except UnicodeDecodeError:
    print("WARN README not utf-8, left as-is"); text = ""
old = None
for cand in ["Custom partitions.csv: nvs @0x9000 (preserved), factory app 2MB @0x20000.",
             "Custom partitions.csv: nvs @0x9000 (preserved), factory app 2MB @0x20000"]:
    if cand in text:
        old = cand
        break
if old:
    # replace that whole line + following app-target line if present
    lines = text.splitlines(keepends=True)
    out = []
    skip_next = False
    for ln in lines:
        if skip_next and "launcher slot" in ln:
            skip_next = False
            continue
        skip_next = False
        if old in ln:
            out.append("Custom partitions.csv = shared knob-launcher map (16MB): nvs 0x9000/0x6000\n")
            out.append("(preserved), phy_init 0xf000, otadata 0x10000, factory launcher\n")
            out.append("0x20000/1MB, ota_0..ota_5 2MB each @0x120000+N*0x200000, assets\n")
            out.append("spiffs 0xD20000/0x2E0000. Rollback ON. App must fit a 2MB OTA slot.\n")
            out.append("Launcher hooks: mark-valid at title, touch-held-at-boot escape to\n")
            out.append("factory, settings LAUNCHER row (boot factory + restart), shared `knob`\n")
            out.append("NVS vol/mode/buzz/bright read at boot + written back on save; hi-score/\n")
            out.append("intel/gain/ppm stay in `signalhunter` NVS.\n")
            skip_next = True
            continue
        out.append(ln)
    readme.write_text("".join(out), encoding="utf-8", newline="")
    print("OK README partitions/hooks")
else:
    print("WARN README partitions line not found, left as-is")

for p in [main, part, PROJ/"sdkconfig.defaults"]:
    print(p, p.stat().st_size, hashlib.sha256(p.read_bytes()).hexdigest()[:16])
print("PATCH DONE")

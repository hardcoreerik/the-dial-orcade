import pathlib, sys
proj = pathlib.Path(r'F:\Ai\ringwarden-knob\proj')
main = proj/'main'/'main.c'
s = main.read_text(encoding='utf-8')
def rep(old, new, label):
    global s
    n = s.count(old)
    assert n == 1, f'{label}: count={n}'
    s = s.replace(old, new)
    print('patched', label)

rep('#include "nvs_flash.h"\n#include "nvs.h"',
    '#include "nvs_flash.h"\n#include "nvs.h"\n#include "esp_err.h"\n#include "esp_ota_ops.h"\n#include "esp_partition.h"\n#include "esp_system.h"',
    'includes')

old_draw = '''static void draw_settings(void) {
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
}'''
new_draw = '''static void draw_settings(void) {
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
}'''
rep(old_draw, new_draw, 'draw_settings')

rep('''static void save_settings(void);
static void save_hi(void);''',
    '''static void save_settings(void);
static void save_hi(void);
static int goto_launcher(void);''', 'goto_launcher decl')
rep('''static void save_settings(void) {}
static void save_hi(void) {}''',
    '''static void save_settings(void) {}
static void save_hi(void) {}
static int goto_launcher(void) { return 0; }''', 'goto_launcher host stub')

old_zones = '''            if (ty > 108 && ty < 156) {
                if (tx < 110) aud_vol_pct = aud_vol_pct > 10 ? aud_vol_pct - 10 : 0;
                else if (tx > 250) aud_vol_pct = aud_vol_pct < 90 ? aud_vol_pct + 10 : 100;
                ev_tick++; buzz(1568, 35);
            } else if (ty >= 156 && ty < 186) {'''
new_zones = '''            if (ty > 84 && ty < 132) {
                if (tx < 110) aud_vol_pct = aud_vol_pct > 10 ? aud_vol_pct - 10 : 0;
                else if (tx > 250) aud_vol_pct = aud_vol_pct < 90 ? aud_vol_pct + 10 : 100;
                ev_tick++; buzz(1568, 35);
            } else if (ty >= 132 && ty < 158) {'''
rep(old_zones, new_zones, 'settings zones vol/audio')
rep('} else if (ty >= 186 && ty < 214) {', '} else if (ty >= 158 && ty < 184) {', 'settings zone buzzer')
rep('} else if (ty >= 214 && ty < 244) {', '} else if (ty >= 184 && ty < 214) {', 'settings zone bright')
rep('''            } else if (ty >= 244) {
                settings_open = 0; save_settings(); ev_tick++; buzz(1319, 40);
            }''',
    '''            } else if (ty >= 214 && ty < 254) {
                // LAUNCHER button: persist settings, boot factory, restart
                save_settings(); ev_tick++; buzz(1568, 60);
                printf("SETTINGS LAUNCHER pressed\\n");
                if (!goto_launcher()) {
                    snprintf(osd_text, sizeof(osd_text), "NO LAUNCHER FOUND");
                    osd_until = t + 1.6f;
                }
            } else if (ty >= 254) {
                settings_open = 0; save_settings(); ev_tick++; buzz(1319, 40);
            }''', 'settings zone launcher/close')

old_load = '''static void load_nvs(void) {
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
    printf("NVS hi=%d ini=%s vol=%d mode=%d buzz=%d bright=%d\\n",
           hi_score, initials, aud_vol_pct, aud_mode, buzzer_on, bright_pct);
}'''
new_load = '''static void load_nvs(void) {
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
        nvs_close(h);
    }
    // shared knob-launcher settings override when present (hi-score untouched)
    if (nvs_open("knob", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        nvs_close(h);
        printf("NVS shared knob settings applied\\n");
    }
    if (aud_vol_pct < 0) aud_vol_pct = 0;
    if (aud_vol_pct > 100) aud_vol_pct = 100;
    if (aud_mode < 0 || aud_mode > 2) aud_mode = 0;
    buzzer_on = buzzer_on ? 1 : 0;
    if (bright_pct < 20) bright_pct = 20;
    if (bright_pct > 100) bright_pct = 100;
    printf("NVS hi=%d ini=%s vol=%d mode=%d buzz=%d bright=%d\\n",
           hi_score, initials, aud_vol_pct, aud_mode, buzzer_on, bright_pct);
}'''
rep(old_load, new_load, 'load_nvs shared knob')

old_save = '''static void save_settings(void) {
    nvs_handle_t h;
    if (nvs_open("ringfall", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "vol", aud_vol_pct);
    nvs_set_i32(h, "mode", aud_mode);
    nvs_set_i32(h, "buzz", buzzer_on);
    nvs_set_i32(h, "bright", bright_pct);
    nvs_commit(h); nvs_close(h);
}'''
new_save = '''static void save_settings(void) {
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
        printf("LAUNCHER: running from factory, no launcher to return to\\n");
        return 0;
    }
    const esp_partition_t *f = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (!f) {
        printf("LAUNCHER: no factory partition found\\n");
        return 0;
    }
    esp_err_t e = esp_ota_set_boot_partition(f);
    if (e != ESP_OK) {
        printf("LAUNCHER: set_boot_partition(factory) failed: %s\\n", esp_err_to_name(e));
        return 0;
    }
    printf("LAUNCHER: boot factory @0x%lx, restarting\\n", (unsigned long)f->address);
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
    printf("LAUNCHER escape: touch down at boot, hold to return to launcher...\\n");
    int down_polls = 0, misses = 0;
    while (down_polls < 30) { // 30 x 20ms = 600ms of confirmed touch-down
        vTaskDelay(pdMS_TO_TICKS(20));
        if (touch_read(&tx, &ty)) { down_polls++; misses = 0; }
        else if (++misses > 2) {
            printf("LAUNCHER escape: released, staying in game\\n");
            return;
        }
    }
    printf("LAUNCHER escape: held at boot, returning to launcher\\n");
    if (!goto_launcher())
        printf("LAUNCHER escape: no factory launcher, staying in game\\n");
}'''
rep(old_save, new_save, 'save_settings + goto_launcher + escape')

rep('''    buzzer_init();
    i2c_init();
    encoder_init();''',
    '''    buzzer_init();
    i2c_init();
    launcher_escape_check(); // touch-held-at-boot -> factory launcher
    encoder_init();''', 'escape call in app_main')

rep('''    state = ST_TITLE;
    printf("TITLE attract hi=%d\\n", hi_score);''',
    '''    state = ST_TITLE;
    printf("TITLE attract hi=%d\\n", hi_score);
    // Title reached = healthy: cancel OTA rollback for this slot.
    // (ESP_ERR_INVALID_STATE on later boots = nothing pending, harmless.)
    printf("OTA mark-valid at title: %s\\n",
           esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));''',
    'mark-valid at title')

main.write_text(s, encoding='utf-8')
print('main.c written', len(s))

# partitions.csv - exact task map: factory 1MB + 6x2MB OTA + assets
parts = """# RINGWARDEN / knob launcher partition table, 16MB flash.
# nvs + phy_init keep their original offsets/sizes so hi-score, bests
# and settings survive. factory = knob launcher, games in OTA slots.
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
"""
(proj/'partitions.csv').write_text(parts, encoding='utf-8')
print('partitions.csv written')

# sdkconfig.defaults
d = proj/'sdkconfig.defaults'
ds = d.read_text(encoding='utf-8')
add = ('CONFIG_PARTITION_TABLE_CUSTOM=y\n'
       'CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"\n'
       'CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y\n')
assert 'PARTITION_TABLE_CUSTOM' not in ds
if not ds.endswith('\n'): ds += '\n'
d.write_text(ds + add, encoding='utf-8')
print('sdkconfig.defaults updated')

# sdkconfig surgical edits
c = proj/'sdkconfig'
cs = c.read_text(encoding='utf-8')
def crep(old, new, label):
    global cs
    n = cs.count(old)
    assert n == 1, f'sdkconfig {label}: count={n}'
    cs = cs.replace(old, new)
    print('sdkconfig', label)
crep('# CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE is not set',
     'CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y', 'rollback')
crep('CONFIG_PARTITION_TABLE_SINGLE_APP=y',
     '# CONFIG_PARTITION_TABLE_SINGLE_APP is not set', 'single-app off')
crep('# CONFIG_PARTITION_TABLE_CUSTOM is not set',
     'CONFIG_PARTITION_TABLE_CUSTOM=y', 'custom on')
crep('CONFIG_PARTITION_TABLE_FILENAME="partitions_singleapp.csv"',
     'CONFIG_PARTITION_TABLE_FILENAME="partitions.csv"', 'filename')
crep('# CONFIG_APP_ROLLBACK_ENABLE is not set',
     'CONFIG_APP_ROLLBACK_ENABLE=y', 'app rollback')
c.write_text(cs, encoding='utf-8')
print('ALL PATCHES OK')

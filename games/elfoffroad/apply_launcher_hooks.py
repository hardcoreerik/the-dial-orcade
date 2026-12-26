import shutil, os, datetime, hashlib, sys
ROOT = r"F:\Ai\elfoffroad-knob-m0"
PROJ = ROOT + r"\proj"
ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
suf = "_prelauncher_" + ts
def backup(p):
    b = p + suf
    assert not os.path.exists(b), b
    shutil.copy2(p, b)
    print("backup", b)
def read(p):
    with open(p, "r", encoding="utf-8", errors="strict") as f: return f.read()
def write(p, s):
    with open(p, "w", encoding="utf-8", newline="\n") as f: f.write(s)
    print("wrote", p, len(s))
def rep(s, old, new, name):
    n = s.count(old)
    assert n == 1, f"{name}: count={n}"
    print("patch", name)
    return s.replace(old, new)

main_bt = PROJ + r"\main\main_bt.c"
for p in [PROJ+r"\main\main.c", main_bt, PROJ+r"\CMakeLists.txt",
          PROJ+r"\sdkconfig", PROJ+r"\sdkconfig.defaults",
          PROJ+r"\sdkconfig_bt.defaults", PROJ+r"\partitions.csv"]:
    backup(p)

s = read(main_bt)
assert "#define ENC_DIR_SIGN (-1)" in s
assert "esp_ota_mark_app_valid" not in s, "hooks already present?"

s = rep(s, '#include "esp_avrc_api.h"',
 '#include "esp_avrc_api.h"\n#include "esp_ota_ops.h"\n#include "esp_partition.h"\n#include "esp_system.h"',
 "includes")

# settings draw: split BT row into BT AUDIO | LAUNCHER
s = rep(s,
'''    ellipse(180, 270, 110, 14, bt_state == BT_CONNECTED ? C(24, 60, 90) : C(40, 44, 70));
    snprintf(buf, sizeof(buf), "BT AUDIO%s", bt_state == BT_CONNECTED ? " *" : "");
    draw_text_c(180, 263, buf, 2, C(150, 210, 255));''',
'''    ellipse(108, 270, 62, 14, bt_state == BT_CONNECTED ? C(24, 60, 90) : C(40, 44, 70));
    snprintf(buf, sizeof(buf), "BT AUDIO%s", bt_state == BT_CONNECTED ? " *" : "");
    draw_text_c(108, 263, buf, 2, C(150, 210, 255));
    ellipse(252, 270, 62, 14, C(90, 40, 30));
    draw_text_c(252, 263, "LAUNCHER", 2, C(255, 190, 150));''',
 "draw_settings launcher button")

helpers = r'''
// ---------- knob launcher hooks (OTA slot) ----------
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
    int tx, ty;
    if (!touch_read(&tx, &ty)) return;
    printf("LAUNCHER touch down at boot x=%d y=%d, hold check...\n", tx, ty);
    for (int i = 0; i < 10; i++) {
        vTaskDelay(pdMS_TO_TICKS(50));
        if (!touch_read(&tx, &ty)) {
            printf("LAUNCHER touch released, normal boot\n");
            return;
        }
    }
    printf("LAUNCHER touch held 500ms at boot -> factory\n");
    goto_launcher();
}
// Shared settings (NVS "knob", launcher-owned): read at boot over the
// elfknob values, write back on every settings save. Bests and the BT
// peer stay in "elfknob", untouched.
static void load_knob_shared(void) {
    nvs_handle_t h;
    if (nvs_open("knob", NVS_READONLY, &h) == ESP_OK) {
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
    if (nvs_open("knob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_commit(h);
        nvs_close(h);
    }
}

'''
s = rep(s, "// ---------- NVS bests ----------",
        helpers.lstrip("\n") + "// ---------- NVS bests ----------", "helpers")

s = rep(s,
'''        nvs_set_i32(h, "buzzer", buzzer_on);
        nvs_commit(h);
        nvs_close(h);
    }
}''',
'''        nvs_set_i32(h, "buzzer", buzzer_on);
        nvs_commit(h);
        nvs_close(h);
    }
    save_knob_shared(); // mirror to launcher-shared "knob" namespace
}''', "save mirror")

s = rep(s, "} else { load_bests(); load_audio_mode(); }",
        "} else { load_bests(); load_audio_mode(); load_knob_shared(); }",
        "boot shared read")

s = rep(s, "    i2c_init();\n    haptic(1, 0);",
        "    i2c_init();\n    launcher_escape_check(); // touch held at boot -> launcher\n    haptic(1, 0);",
        "escape call")

s = rep(s, "                } else if (y > 258 && y <= 286) { // BT AUDIO panel",
'''                } else if (y > 262 && y <= 286 && x >= 180) { // LAUNCHER
                    save_audio_mode();
                    haptic(1, 0);
                    printf("SETTINGS launcher tap\\n");
                    goto_launcher();
                } else if (y > 262 && y <= 286 && x < 180) { // BT AUDIO panel''',
        "settings launcher tap")

s = rep(s,
'''        xSemaphoreTake(trans_done, portMAX_DELAY);
        lcd_push_async(fb[cur]);
        cur ^= 1;''',
'''        xSemaphoreTake(trans_done, portMAX_DELAY);
        lcd_push_async(fb[cur]);
        cur ^= 1;
        {   // rollback: first title frame pushed = healthy, mark valid once
            static int ota_marked;
            if (!ota_marked) {
                ota_marked = 1;
                esp_err_t e = esp_ota_mark_app_valid_cancel_rollback();
                printf("OTA mark_valid=%s state=%d\\n", esp_err_to_name(e), state);
            }
        }''', "mark valid")

assert "#define ENC_DIR_SIGN (-1)" in s
write(main_bt, s)
write(PROJ + r"\main\main.c", s)  # build source = BT + hooks

# partitions.csv: exact task map (6 x 2MB OTA slots)
parts = """# Knob launcher partition table, 16MB flash (6 x 2MB OTA slots).
# nvs + phy_init keep their offsets/sizes so bests/settings survive.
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
write(PROJ + r"\partitions.csv", parts)

# sdkconfig_bt.defaults += rollback; sdkconfig.defaults = that
btdef = read(PROJ + r"\sdkconfig_bt.defaults")
if "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE" not in btdef:
    btdef = btdef.rstrip("\n") + "\nCONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y\n"
write(PROJ + r"\sdkconfig_bt.defaults", btdef)
write(PROJ + r"\sdkconfig.defaults", btdef)

# CMakeLists.txt = BT version (bt component not excluded)
write(PROJ + r"\CMakeLists.txt", read(PROJ + r"\CMakeLists_bt.txt"))

# sdkconfig = BT backup with rollback on
cfg = read(PROJ + r"\sdkconfig_bt_backup")
cfg = rep(cfg, "# CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE is not set",
          "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y", "sdkconfig rollback")
cfg = rep(cfg, "# CONFIG_APP_ROLLBACK_ENABLE is not set",
          "CONFIG_APP_ROLLBACK_ENABLE=y", "sdkconfig app rollback")
assert "CONFIG_BT_ENABLED=y" in cfg and "CONFIG_PARTITION_TABLE_CUSTOM=y" in cfg
write(PROJ + r"\sdkconfig", cfg)
print("ALL PATCHES OK", ts)

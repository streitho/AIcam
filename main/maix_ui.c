#include "maix_ui.h"
#include "maix_ai.h"
#include "maix_camera.h"
#include "maix_comm.h"
#include "maix_cv.h"
#include "maix_hw.h"
#include "maix_py.h"
#include "maix_wifi.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/esp32_p4_eye.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "maix_ui";

static lv_display_t *s_disp = NULL;
static lv_group_t *s_grp = NULL;
static volatile maix_app_id_t s_cur_app = MAIX_APP_LAUNCHER;
static volatile int s_sub_mode = 0; /* Preset/submode toggled via encoder inside apps */

/* Shared frame buffers in PSRAM */
static uint16_t *s_work_320 = NULL; /* 320x240 RGB565 */
static uint16_t *s_lcd_240 = NULL;  /* 240x240 RGB565 displayed in LVGL */
static lv_image_dsc_t s_cam_img_dsc;

/* UI widgets */
static lv_obj_t *s_scr_launcher = NULL;
static lv_obj_t *s_lbl_status_top = NULL;
static lv_obj_t *s_scr_live = NULL;
static lv_obj_t *s_img_live = NULL;
static lv_obj_t *s_lbl_live_hud = NULL;
static lv_obj_t *s_btn_live_act = NULL;
static lv_obj_t *s_scr_py_list = NULL;
static lv_obj_t *s_scr_info = NULL;
static lv_obj_t *s_lbl_info_body = NULL;

static volatile bool s_ui_switch_req = false;
static volatile maix_app_id_t s_ui_switch_target = MAIX_APP_LAUNCHER;
static volatile bool s_frame_dirty = false;
static char s_live_hud_txt[96] = {0};

/* Script paths for Py Apps list */
static char s_script_paths[16][96];
static int s_script_count = 0;

const char *maix_ui_app_name(maix_app_id_t app)
{
    switch (app) {
    case MAIX_APP_LAUNCHER:  return "Launcher";
    case MAIX_APP_CAMERA:    return "Camera";
    case MAIX_APP_FACE_AI:   return "Face AI";
    case MAIX_APP_PERSON_AI: return "Person AI";
    case MAIX_APP_BLOBS:     return "Find Blobs";
    case MAIX_APP_QR:        return "QR Scanner";
    case MAIX_APP_LINE_EDGE: return "Line/Edge";
    case MAIX_APP_PY_APPS:   return "Py Apps";
    case MAIX_APP_PY_LIVE:   return "MaixPy";
    case MAIX_APP_AUDIO:     return "Audio Mic";
    case MAIX_APP_WEB_INFO:  return "Web/Sys";
    default:                 return "Unknown";
    }
}

static void bind_all_indevs_to_group(lv_group_t *g)
{
    lv_indev_t *indev = lv_indev_get_next(NULL);
    while (indev) {
        lv_indev_type_t tp = lv_indev_get_type(indev);
        if (tp == LV_INDEV_TYPE_ENCODER || tp == LV_INDEV_TYPE_KEYPAD) {
            lv_indev_set_group(indev, g);
        }
        indev = lv_indev_get_next(indev);
    }
}

static void clear_and_repopulate_group(lv_obj_t *container)
{
    if (!s_grp) return;
    lv_group_remove_all_objs(s_grp);
    if (!container) return;
    uint32_t cnt = lv_obj_get_child_count(container);
    for (uint32_t i = 0; i < cnt; i++) {
        lv_obj_t *child = lv_obj_get_child(container, i);
        if (lv_obj_has_flag(child, LV_OBJ_FLAG_CLICKABLE)) {
            lv_group_add_obj(s_grp, child);
        }
    }
}

static void style_btn(lv_obj_t *btn, uint32_t bg_hex)
{
    lv_obj_set_style_bg_color(btn, lv_color_hex(bg_hex), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn, 8, 0);
    lv_obj_set_style_border_width(btn, 2, LV_STATE_FOCUSED);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x00F5D4), LV_STATE_FOCUSED);
    lv_obj_set_style_border_width(btn, 1, 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x2D3748), 0);
    lv_obj_set_style_pad_ver(btn, 7, 0);
    lv_obj_set_style_pad_hor(btn, 10, 0);
}

static void on_launcher_item_click(lv_event_t *e)
{
    maix_app_id_t target = (maix_app_id_t)(intptr_t)lv_event_get_user_data(e);
    maix_ui_set_app(target);
}

static void on_live_action_click(lv_event_t *e)
{
    (void)e;
    maix_app_id_t app = s_cur_app;
    if (app == MAIX_APP_CAMERA) {
        char path[96] = {0};
        if (maix_cam_capture_photo(path, sizeof(path)) == ESP_OK) {
            snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Saved photo!");
        }
    } else if (app == MAIX_APP_BLOBS) {
        s_sub_mode = (s_sub_mode + 1) & 3;
    } else if (app == MAIX_APP_LINE_EDGE) {
        s_sub_mode = (s_sub_mode + 1) % 3;
    } else if (app == MAIX_APP_AUDIO) {
        char path[96];
        snprintf(path, sizeof(path), "%s/%s", maix_hw_storage_root(),
                 maix_hw_sd_mounted() ? "recordings/mic_clip.wav" : "mic_clip.wav");
        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Recording 2s WAV...");
        maix_hw_mic_record_wav(path, 2000);
        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Saved mic_clip.wav");
    } else if (app == MAIX_APP_PY_LIVE) {
        maix_py_stop();
        maix_ui_set_app(MAIX_APP_LAUNCHER);
    } else {
        maix_hw_set_led(!maix_hw_get_led());
    }
}

static void on_live_key(lv_event_t *e)
{
    uint32_t key = lv_event_get_key(e);
    if (s_cur_app == MAIX_APP_CAMERA) {
        float z = maix_cam_get_zoom();
        if (key == LV_KEY_RIGHT || key == LV_KEY_UP) maix_cam_set_zoom(z + 0.25f);
        else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) maix_cam_set_zoom(z - 0.25f);
    } else if (s_cur_app == MAIX_APP_BLOBS) {
        if (key == LV_KEY_RIGHT || key == LV_KEY_UP) s_sub_mode = (s_sub_mode + 1) & 3;
        else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) s_sub_mode = (s_sub_mode + 3) & 3;
    } else if (s_cur_app == MAIX_APP_LINE_EDGE) {
        if (key == LV_KEY_RIGHT || key == LV_KEY_UP) s_sub_mode = (s_sub_mode + 1) % 3;
        else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) s_sub_mode = (s_sub_mode + 2) % 3;
    }
}

static void on_script_click(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0) {
        maix_ui_set_app(MAIX_APP_LAUNCHER);
        return;
    }
    if (idx < s_script_count) {
        maix_ui_set_app(MAIX_APP_PY_LIVE);
        maix_py_run_file(s_script_paths[idx]);
    }
}

static void on_info_action_click(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act == 0) {
        maix_hw_set_led(!maix_hw_get_led());
    } else if (act == 1) {
        int b = maix_hw_get_brightness() + 20;
        if (b > 100) b = 20;
        maix_hw_set_brightness(b);
    } else if (act == 2) {
        maix_ui_set_app(MAIX_APP_LAUNCHER);
    }
}

static void build_launcher_screen(void)
{
    s_scr_launcher = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_launcher, lv_color_hex(0x0B1020), 0);
    lv_obj_set_style_pad_all(s_scr_launcher, 0, 0);

    /* Top bar */
    lv_obj_t *top = lv_obj_create(s_scr_launcher);
    lv_obj_set_size(top, 240, 26);
    lv_obj_set_pos(top, 0, 0);
    lv_obj_set_style_bg_color(top, lv_color_hex(0x16213E), 0);
    lv_obj_set_style_border_width(top, 0, 0);
    lv_obj_set_style_radius(top, 0, 0);
    lv_obj_set_style_pad_hor(top, 6, 0);
    lv_obj_set_style_pad_ver(top, 4, 0);
    lv_obj_remove_flag(top, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_status_top = lv_label_create(top);
    lv_label_set_text(s_lbl_status_top, "MaixOS P4-EYE");
    lv_obj_set_style_text_color(s_lbl_status_top, lv_color_hex(0x00F5D4), 0);
    lv_obj_set_style_text_font(s_lbl_status_top, &lv_font_montserrat_12, 0);

    /* Scrollable app list */
    lv_obj_t *list = lv_obj_create(s_scr_launcher);
    lv_obj_set_size(list, 240, 214);
    lv_obj_set_pos(list, 0, 26);
    lv_obj_set_style_bg_opa(list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(list, 0, 0);
    lv_obj_set_style_pad_all(list, 6, 0);
    lv_obj_set_style_pad_row(list, 6, 0);
    lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);

    typedef struct { const char *title; const char *sub; maix_app_id_t id; uint32_t col; } item_t;
    static const item_t items[] = {
        {"Camera & Rec",  "Photo / Zoom / MJPEG",   MAIX_APP_CAMERA,    0x1B3A4B},
        {"Face AI",       "ESP-DL + 5 Keypoints",   MAIX_APP_FACE_AI,   0x1D4D4F},
        {"Person AI",     "ESP-DL Pedestrian Det",  MAIX_APP_PERSON_AI, 0x2D3A6E},
        {"Find Blobs",    "CIE-LAB Color Tracker",  MAIX_APP_BLOBS,     0x4A2545},
        {"QR Scanner",    "Finder + CommProtocol",  MAIX_APP_QR,        0x3B3355},
        {"Line / Edge",   "Follower / Sobel / Mot", MAIX_APP_LINE_EDGE, 0x2B4162},
        {"Py Apps",       "Run MaixPy v4 Scripts",  MAIX_APP_PY_APPS,   0x1E4620},
        {"Audio Mic",     "PDM VU + WAV Recorder",  MAIX_APP_AUDIO,     0x513252},
        {"Web IDE / Sys", "Wi-Fi 6 IP / LED / Bat", MAIX_APP_WEB_INFO,  0x243447},
    };

    for (size_t i = 0; i < sizeof(items) / sizeof(items[0]); i++) {
        lv_obj_t *btn = lv_button_create(list);
        lv_obj_set_width(btn, 224);
        style_btn(btn, items[i].col);
        lv_obj_set_flex_flow(btn, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_style_pad_row(btn, 2, 0);

        lv_obj_t *l1 = lv_label_create(btn);
        lv_label_set_text(l1, items[i].title);
        lv_obj_set_style_text_color(l1, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(l1, &lv_font_montserrat_16, 0);

        lv_obj_t *l2 = lv_label_create(btn);
        lv_label_set_text(l2, items[i].sub);
        lv_obj_set_style_text_color(l2, lv_color_hex(0xB8C7E0), 0);
        lv_obj_set_style_text_font(l2, &lv_font_montserrat_12, 0);

        lv_obj_add_event_cb(btn, on_launcher_item_click, LV_EVENT_CLICKED, (void *)(intptr_t)items[i].id);
    }
    lv_obj_set_user_data(s_scr_launcher, list);
}

static void build_live_screen(void)
{
    s_scr_live = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_live, lv_color_hex(0x000000), 0);
    lv_obj_set_style_pad_all(s_scr_live, 0, 0);
    lv_obj_remove_flag(s_scr_live, LV_OBJ_FLAG_SCROLLABLE);

    s_img_live = lv_image_create(s_scr_live);
    lv_obj_set_pos(s_img_live, 0, 0);
    lv_image_set_src(s_img_live, &s_cam_img_dsc);

    /* Focusable invisible action overlay for encoder wheel/press inside live apps */
    s_btn_live_act = lv_button_create(s_scr_live);
    lv_obj_set_size(s_btn_live_act, 240, 24);
    lv_obj_set_pos(s_btn_live_act, 0, 216);
    lv_obj_set_style_bg_color(s_btn_live_act, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_btn_live_act, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_btn_live_act, 0, 0);
    lv_obj_set_style_radius(s_btn_live_act, 0, 0);
    lv_obj_set_style_pad_all(s_btn_live_act, 2, 0);

    s_lbl_live_hud = lv_label_create(s_btn_live_act);
    lv_label_set_text(s_lbl_live_hud, "BTN1=Back  ENC=Action");
    lv_obj_set_style_text_color(s_lbl_live_hud, lv_color_hex(0x00F5D4), 0);
    lv_obj_set_style_text_font(s_lbl_live_hud, &lv_font_montserrat_12, 0);
    lv_obj_center(s_lbl_live_hud);

    lv_obj_add_event_cb(s_btn_live_act, on_live_action_click, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(s_btn_live_act, on_live_key, LV_EVENT_KEY, NULL);
}

static void populate_py_list_screen(void)
{
    if (s_scr_py_list) {
        lv_obj_delete(s_scr_py_list);
        s_scr_py_list = NULL;
    }
    s_scr_py_list = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_py_list, lv_color_hex(0x0B1020), 0);
    lv_obj_set_style_pad_all(s_scr_py_list, 6, 0);
    lv_obj_set_style_pad_row(s_scr_py_list, 6, 0);
    lv_obj_set_flex_flow(s_scr_py_list, LV_FLEX_FLOW_COLUMN);

    lv_obj_t *hdr = lv_label_create(s_scr_py_list);
    lv_label_set_text(hdr, "MaixPy v4 Scripts");
    lv_obj_set_style_text_color(hdr, lv_color_hex(0x00F5D4), 0);
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_16, 0);

    s_script_count = 0;
    const char *dirs[2] = {MAIX_SD_ROOT "/scripts", MAIX_SPIFFS_ROOT};
    for (int d = 0; d < 2; d++) {
        DIR *dir = opendir(dirs[d]);
        if (!dir) continue;
        struct dirent *ent;
        while ((ent = readdir(dir)) != NULL && s_script_count < 16) {
            if (!strstr(ent->d_name, ".py")) continue;
            snprintf(s_script_paths[s_script_count], sizeof(s_script_paths[0]), "%s/%s", dirs[d], ent->d_name);
            lv_obj_t *btn = lv_button_create(s_scr_py_list);
            lv_obj_set_width(btn, 224);
            style_btn(btn, d == 0 ? 0x1E4620 : 0x1F364D);
            lv_obj_t *lbl = lv_label_create(btn);
            lv_label_set_text(lbl, ent->d_name);
            lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
            lv_obj_add_event_cb(btn, on_script_click, LV_EVENT_CLICKED, (void *)(intptr_t)s_script_count);
            s_script_count++;
        }
        closedir(dir);
    }

    lv_obj_t *back = lv_button_create(s_scr_py_list);
    lv_obj_set_width(back, 224);
    style_btn(back, 0x3D2645);
    lv_obj_t *bl = lv_label_create(back);
    lv_label_set_text(bl, "< Back to Launcher");
    lv_obj_set_style_text_color(bl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(back, on_script_click, LV_EVENT_CLICKED, (void *)(intptr_t)-1);
}

static void build_info_screen(void)
{
    s_scr_info = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_info, lv_color_hex(0x0B1020), 0);
    lv_obj_set_style_pad_all(s_scr_info, 6, 0);
    lv_obj_set_style_pad_row(s_scr_info, 5, 0);
    lv_obj_set_flex_flow(s_scr_info, LV_FLEX_FLOW_COLUMN);

    lv_obj_t *hdr = lv_label_create(s_scr_info);
    lv_label_set_text(hdr, "Web IDE & System");
    lv_obj_set_style_text_color(hdr, lv_color_hex(0x00F5D4), 0);
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_16, 0);

    s_lbl_info_body = lv_label_create(s_scr_info);
    lv_obj_set_width(s_lbl_info_body, 224);
    lv_obj_set_style_text_color(s_lbl_info_body, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_font(s_lbl_info_body, &lv_font_montserrat_12, 0);
    lv_label_set_text(s_lbl_info_body, "Loading...");

    static const char *acts[3] = {"Toggle Fill LED", "Cycle Brightness", "< Back to Launcher"};
    static const uint32_t cols[3] = {0x3A4F41, 0x243B55, 0x3D2645};
    for (int i = 0; i < 3; i++) {
        lv_obj_t *btn = lv_button_create(s_scr_info);
        lv_obj_set_width(btn, 224);
        style_btn(btn, cols[i]);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, acts[i]);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_add_event_cb(btn, on_info_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }
}

static void apply_screen_switch_locked(maix_app_id_t target)
{
    if (target != MAIX_APP_PY_LIVE && maix_py_is_running()) {
        maix_py_stop();
    }
    s_cur_app = target;
    s_sub_mode = 0;

    if (target == MAIX_APP_LAUNCHER) {
        lv_screen_load(s_scr_launcher);
        clear_and_repopulate_group((lv_obj_t *)lv_obj_get_user_data(s_scr_launcher));
    } else if (target == MAIX_APP_PY_APPS) {
        populate_py_list_screen();
        lv_screen_load(s_scr_py_list);
        clear_and_repopulate_group(s_scr_py_list);
    } else if (target == MAIX_APP_WEB_INFO) {
        lv_screen_load(s_scr_info);
        clear_and_repopulate_group(s_scr_info);
    } else {
        lv_screen_load(s_scr_live);
        lv_group_remove_all_objs(s_grp);
        lv_group_add_obj(s_grp, s_btn_live_act);
        lv_group_focus_obj(s_btn_live_act);
        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s | BTN1=Back", maix_ui_app_name(target));
        lv_label_set_text(s_lbl_live_hud, s_live_hud_txt);
    }
}

static void ui_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_ui_switch_req) {
        s_ui_switch_req = false;
        apply_screen_switch_locked(s_ui_switch_target);
    }

    if (s_cur_app == MAIX_APP_LAUNCHER && s_lbl_status_top) {
        maix_wifi_status_t wst;
        maix_wifi_get_status(&wst);
        int bp = maix_hw_battery_pct();
        char buf[64];
        snprintf(buf, sizeof(buf), "MaixOS | %s | %d%%",
                 wst.sta_connected ? wst.sta_ip : (wst.ap_active ? "192.168.4.1" : "NoWiFi"),
                 bp >= 0 ? bp : 100);
        lv_label_set_text(s_lbl_status_top, buf);
    } else if (s_cur_app == MAIX_APP_WEB_INFO && s_lbl_info_body) {
        maix_wifi_status_t wst;
        maix_wifi_get_status(&wst);
        maix_cam_status_t cst;
        maix_cam_get_status(&cst);
        char buf[256];
        snprintf(buf, sizeof(buf),
                 "Web IDE: http://%s\n"
                 "SoftAP : %s (maixcam2)\n"
                 "MJPEG  : :81/stream  Comm: :5555\n"
                 "Camera : %s (%.1f fps)\n"
                 "PSRAM  : %lu KB  Bat: %dmV\n"
                 "SD Card: %s  LED: %s  BL: %d%%",
                 maix_wifi_best_ip(),
                 wst.ap_ssid[0] ? wst.ap_ssid : "MaixP4-EYE",
                 cst.status, cst.fps,
                 (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
                 maix_hw_battery_mv(),
                 maix_hw_sd_mounted() ? "Mounted" : "SPIFFS",
                 maix_hw_get_led() ? "ON" : "OFF",
                 maix_hw_get_brightness());
        lv_label_set_text(s_lbl_info_body, buf);
    } else if (s_frame_dirty && s_img_live) {
        s_frame_dirty = false;
        lv_obj_invalidate(s_img_live);
        if (s_lbl_live_hud && s_live_hud_txt[0]) {
            lv_label_set_text(s_lbl_live_hud, s_live_hud_txt);
        }
    }
}

static void back_btn_handler(bool long_press)
{
    if (long_press) {
        maix_hw_set_led(!maix_hw_get_led());
        return;
    }
    if (s_cur_app != MAIX_APP_LAUNCHER) {
        maix_py_stop();
        maix_ui_set_app(MAIX_APP_LAUNCHER);
    }
}

/* Built-in native vision apps worker task */
static void vision_worker_task(void *arg)
{
    (void)arg;
    int64_t t_last = esp_timer_get_time();
    float app_fps = 0.0f;

    while (1) {
        maix_app_id_t app = s_cur_app;
        if (app == MAIX_APP_LAUNCHER || app == MAIX_APP_PY_APPS || app == MAIX_APP_WEB_INFO) {
            /* Keep background JPEG streamer alive at ~5 fps while in launcher */
            if (maix_cam_read_rgb565(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 100)) {
                maix_cam_publish_display_frame(s_work_320, MAIX_CAM_W, MAIX_CAM_H);
            }
            vTaskDelay(pdMS_TO_TICKS(180));
            continue;
        }
        if (app == MAIX_APP_PY_LIVE) {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        if (app == MAIX_APP_AUDIO) {
            int16_t wave[120];
            float rms = maix_hw_mic_rms(wave, 120);
            maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 0, 0, MAIX_CAM_W, MAIX_CAM_H, MAIX_RGB565(12, 18, 34));
            maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, 12, "PDM MICROPHONE", MAIX_COL_CYAN, 2);
            /* Waveform */
            for (int i = 1; i < 120; i++) {
                int x0 = 40 + (i - 1) * 2;
                int x1 = 40 + i * 2;
                int y0 = 120 + (wave[i - 1] >> 8);
                int y1 = 120 + (wave[i] >> 8);
                maix_draw_line(s_work_320, MAIX_CAM_W, MAIX_CAM_H, x0, y0, x1, y1, MAIX_COL_GREEN, 2);
            }
            /* VU bar */
            int bar = (int)(rms * 600.0f);
            if (bar > 200) bar = 200;
            maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 60, 182, 200, 16, MAIX_COL_WHITE, 1);
            maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 62, 184, bar > 4 ? bar - 4 : 0, 12,
                                  bar > 140 ? MAIX_COL_RED : MAIX_COL_GREEN);
            snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Mic RMS %.3f | ENC=Rec 2s WAV", rms);
            maix_cv_crop_to_240(s_work_320, s_lcd_240);
            maix_cam_publish_display_frame(s_work_320, MAIX_CAM_W, MAIX_CAM_H);
            s_frame_dirty = true;
            vTaskDelay(pdMS_TO_TICKS(35));
            continue;
        }

        /* Grab live 320x240 camera frame */
        maix_cam_read_rgb565(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 100);

        int64_t now = esp_timer_get_time();
        if (now > t_last) {
            float inst = 1000000.0f / (float)(now - t_last);
            app_fps = app_fps * 0.75f + inst * 0.25f;
        }
        t_last = now;

        if (app == MAIX_APP_CAMERA) {
            if (maix_cam_is_recording()) {
                maix_draw_circle(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 56, 18, 6, MAIX_COL_RED, -1);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 68, 14, "REC", MAIX_COL_RED, 1);
            }
            snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "CAM %.1ffps %.1fx | ENC=Snap", app_fps, maix_cam_get_zoom());
        } else if (app == MAIX_APP_FACE_AI) {
            maix_ai_det_t dets[8];
            float ms = 0.0f;
            int n = maix_ai_detect(MAIX_AI_MODEL_FACE, s_work_320, MAIX_CAM_W, MAIX_CAM_H, 0.50f, dets, 8, &ms);
            for (int i = 0; i < n; i++) {
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, dets[i].x, dets[i].y, dets[i].w, dets[i].h, MAIX_COL_GREEN, 2);
                char tag[24];
                snprintf(tag, sizeof(tag), "face %.2f", dets[i].score);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, dets[i].x, dets[i].y > 10 ? dets[i].y - 10 : 0, tag, MAIX_COL_GREEN, 1);
                for (int k = 0; k < dets[i].num_keypoints; k++) {
                    maix_draw_circle(s_work_320, MAIX_CAM_W, MAIX_CAM_H, dets[i].keypoints[k * 2], dets[i].keypoints[k * 2 + 1], 2, MAIX_COL_YELLOW, -1);
                }
            }
            if (n > 0) {
                char msg[96];
                snprintf(msg, sizeof(msg), "FACE:%d,%d,%d,%d,%.2f", dets[0].x, dets[0].y, dets[0].w, dets[0].h, dets[0].score);
                maix_comm_report_text(0x10, msg);
            }
            snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Face:%d  %.0fms  %.1ffps", n, ms, app_fps);
        } else if (app == MAIX_APP_PERSON_AI) {
            maix_ai_det_t dets[8];
            float ms = 0.0f;
            int n = maix_ai_detect(MAIX_AI_MODEL_PEDESTRIAN, s_work_320, MAIX_CAM_W, MAIX_CAM_H, 0.55f, dets, 8, &ms);
            for (int i = 0; i < n; i++) {
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, dets[i].x, dets[i].y, dets[i].w, dets[i].h, MAIX_COL_CYAN, 2);
                char tag[24];
                snprintf(tag, sizeof(tag), "person %.2f", dets[i].score);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, dets[i].x, dets[i].y > 10 ? dets[i].y - 10 : 0, tag, MAIX_COL_CYAN, 1);
            }
            if (n > 0) {
                char msg[96];
                snprintf(msg, sizeof(msg), "PERSON:%d,%d,%d,%d,%.2f", dets[0].x, dets[0].y, dets[0].w, dets[0].h, dets[0].score);
                maix_comm_report_text(0x11, msg);
            }
            snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Person:%d  %.0fms  %.1ffps", n, ms, app_fps);
        } else if (app == MAIX_APP_BLOBS) {
            int pre = s_sub_mode & 3;
            maix_lab_thresh_t th = maix_cv_preset_thresh(pre);
            uint16_t col = maix_cv_preset_color(pre);
            maix_blob_t blobs[8];
            int nb = maix_cv_find_blobs(s_work_320, MAIX_CAM_W, MAIX_CAM_H, &th, 1, 200, 100, blobs, 8);
            for (int i = 0; i < nb; i++) {
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, blobs[i].x, blobs[i].y, blobs[i].w, blobs[i].h, col, 2);
                maix_draw_cross(s_work_320, MAIX_CAM_W, MAIX_CAM_H, blobs[i].cx, blobs[i].cy, MAIX_COL_WHITE, 5);
            }
            if (nb > 0) {
                char msg[96];
                snprintf(msg, sizeof(msg), "BLOB:%s,%d,%d,%d,%d", maix_cv_preset_name(pre), blobs[0].cx, blobs[0].cy, blobs[0].w, blobs[0].h);
                maix_comm_report_text(0x12, msg);
            }
            snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Blob[%s]:%d %.1ffps ENC=Next", maix_cv_preset_name(pre), nb, app_fps);
        } else if (app == MAIX_APP_QR) {
            maix_qrcode_t qrs[2];
            int nq = maix_cv_find_qrcodes(s_work_320, MAIX_CAM_W, MAIX_CAM_H, qrs, 2);
            for (int i = 0; i < nq; i++) {
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, qrs[i].x, qrs[i].y, qrs[i].w, qrs[i].h, MAIX_COL_YELLOW, 2);
                for (int c = 0; c < 3; c++) {
                    maix_draw_circle(s_work_320, MAIX_CAM_W, MAIX_CAM_H, qrs[i].corners[c * 2], qrs[i].corners[c * 2 + 1], 4, MAIX_COL_RED, -1);
                }
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, qrs[i].x, qrs[i].y > 10 ? qrs[i].y - 10 : 0, qrs[i].payload, MAIX_COL_YELLOW, 1);
                maix_comm_report_text(0x13, qrs[i].payload);
            }
            snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "QR:%d  %.1ffps | BTN1=Back", nq, app_fps);
        } else if (app == MAIX_APP_LINE_EDGE) {
            int m = s_sub_mode % 3;
            if (m == 0) {
                maix_line_t lines[4];
                int nl = maix_cv_find_lines(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 35, lines, 4);
                for (int i = 0; i < nl; i++) {
                    maix_draw_line(s_work_320, MAIX_CAM_W, MAIX_CAM_H, lines[i].x1, lines[i].y1, lines[i].x2, lines[i].y2, MAIX_COL_GREEN, 3);
                }
                if (nl > 0) {
                    char msg[64];
                    snprintf(msg, sizeof(msg), "LINE:theta=%d,rho=%d", lines[0].theta, lines[0].rho);
                    maix_comm_report_text(0x14, msg);
                }
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Line:%d %ddeg ENC=Mode", nl, nl > 0 ? lines[0].theta : 0);
            } else if (m == 1) {
                maix_cv_find_edges(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 42, true);
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Sobel Edges %.1ffps ENC=Mode", app_fps);
            } else {
                maix_motion_t mot;
                maix_cv_detect_motion(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 24, &mot);
                if (mot.detected) {
                    maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, mot.x, mot.y, mot.w, mot.h, MAIX_COL_ORANGE, 2);
                    maix_comm_report_text(0x15, "MOTION");
                }
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Motion:%s E=%.1f ENC=Mode", mot.detected ? "YES" : "no", mot.energy);
            }
        }

        maix_cv_crop_to_240(s_work_320, s_lcd_240);
        maix_cam_publish_display_frame(s_work_320, MAIX_CAM_W, MAIX_CAM_H);
        s_frame_dirty = true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void maix_ui_push_py_frame(const uint16_t *rgb565_320x240)
{
    if (!rgb565_320x240 || !s_lcd_240) return;
    maix_cv_crop_to_240(rgb565_320x240, s_lcd_240);
    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Py: %s | BTN1=Stop", maix_py_running_name());
    s_frame_dirty = true;
}

void maix_ui_set_app(maix_app_id_t app)
{
    if (app >= MAIX_APP_COUNT) return;
    s_ui_switch_target = app;
    s_ui_switch_req = true;
}

void maix_ui_enter_py_live(void)
{
    maix_ui_set_app(MAIX_APP_PY_LIVE);
}

maix_app_id_t maix_ui_get_app(void) { return s_cur_app; }

void maix_ui_init(lv_display_t *disp)
{
    s_disp = disp;
    s_work_320 = (uint16_t *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_lcd_240 = (uint16_t *)heap_caps_calloc(240 * 240, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    memset(&s_cam_img_dsc, 0, sizeof(s_cam_img_dsc));
    s_cam_img_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    s_cam_img_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    s_cam_img_dsc.header.w = 240;
    s_cam_img_dsc.header.h = 240;
    s_cam_img_dsc.header.stride = 240 * 2;
    s_cam_img_dsc.data_size = 240 * 240 * 2;
    s_cam_img_dsc.data = (const uint8_t *)s_lcd_240;

    if (bsp_display_lock(0)) {
        s_grp = lv_group_create();
        lv_group_set_default(s_grp);
        bind_all_indevs_to_group(s_grp);

        build_launcher_screen();
        build_live_screen();
        build_info_screen();

        apply_screen_switch_locked(MAIX_APP_LAUNCHER);
        lv_timer_create(ui_timer_cb, 33, NULL);
        bsp_display_unlock();
    }

    maix_py_set_frame_cb(maix_ui_push_py_frame);
    maix_hw_register_back_btn_cb(back_btn_handler);
    xTaskCreatePinnedToCore(vision_worker_task, "maix_vis", 8192, NULL, 5, NULL, 1);
    ESP_LOGI(TAG, "MaixOS 240x240 LVGL launcher started");
}

#include "maix_ui.h"
#include "maix_ai.h"
#include "maix_ble.h"
#include "maix_camera.h"
#include "maix_comm.h"
#include "maix_cv.h"
#include "maix_filters.h"
#include "maix_hw.h"
#include "maix_py.h"
#include "maix_radar.h"
#include "maix_sonic.h"
#include "maix_usb.h"
#include "maix_vec3d.h"
#include "maix_wifi.h"

#include <dirent.h>
#include <math.h>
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
static lv_indev_t *s_indev_enc = NULL; /* Top rotary wheel (GPIO 48/47 + press GPIO 2) */
static lv_indev_t *s_indev_btn = NULL; /* 3 side buttons next to display (GPIO 3/4/5) */
static volatile maix_app_id_t s_cur_app = MAIX_APP_LAUNCHER;
static volatile int s_sub_mode = 0; /* Preset/submode toggled via encoder inside apps */
typedef enum {
    CAM_WHEEL_ZOOM = 0,
    CAM_WHEEL_EXP  = 1,
    CAM_WHEEL_ISO  = 2,
    CAM_WHEEL_COUNT
} cam_wheel_mode_t;
static volatile cam_wheel_mode_t s_cam_wheel_mode = CAM_WHEEL_ZOOM;
static int s_enc_click_cnt = 0;
static int64_t s_enc_last_click_us = 0;
static bool s_enc_pressing = false;
static bool s_enc_long_fired = false;
static int64_t s_enc_press_start_us = 0;
static int64_t s_rec_ui_start_us = 0;
static bool s_was_exp_eval = false;
static bool s_was_iso_eval = false;
static int64_t s_cam_toast_until_us = 0;
static char s_cam_toast[48] = {0};
static volatile bool s_cam_photo_req = false;

/* Interactive CV Filters wheel state machine */
typedef enum {
    FLT_UI_SELECT_FILTER = 0, /* Wheel: browse filters; 1x=Turn ON & Config Params; 2x=Save/Reset Menu */
    FLT_UI_SELECT_PARAM  = 1, /* Wheel: switch params + Active; 1x=Adjust Param; 2x=Back to Filters */
    FLT_UI_EDIT_PARAM    = 2, /* Wheel: adjust param live; 1x=Save Param; 2x=Back to Params */
    FLT_UI_SAVE_RESET    = 3, /* Wheel: Save / Reset All / Cancel; 1x/2x=Execute */
} flt_ui_state_t;

static volatile flt_ui_state_t s_flt_state = FLT_UI_SELECT_FILTER;
static volatile int s_flt_cursor = (int)MAIX_FLT_XOR_CONTRAST; /* 1 .. MAIX_FLT_COUNT-1 */
static volatile int s_flt_param_idx = 0;
static float s_flt_param_saved_val = 0.0f;
static volatile bool s_flt_param_dirty = false;
static volatile int s_flt_save_cursor = 0; /* 0=Save&Keep, 1=ResetAll, 2=Cancel */

/* Shared frame buffers in PSRAM */
static uint16_t *s_work_320 = NULL; /* 320x240 RGB565 */
static uint16_t *s_lcd_240 = NULL;  /* 240x240 RGB565 displayed in LVGL */
static lv_image_dsc_t s_cam_img_dsc;

/* UI widgets */
static lv_obj_t *s_scr_launcher = NULL;
static lv_obj_t *s_lbl_status_top = NULL;
static lv_obj_t *s_btn_network = NULL;
static lv_obj_t *s_lbl_network_title = NULL;
static lv_obj_t *s_lbl_network_sub = NULL;
static lv_obj_t *s_scr_network = NULL;
static lv_obj_t *s_lbl_net_status = NULL;
static lv_obj_t *s_btn_net_ap = NULL;
static lv_obj_t *s_lbl_net_ap_t = NULL;
static lv_obj_t *s_lbl_net_ap_s = NULL;
static lv_obj_t *s_btn_net_usb_lan = NULL;
static lv_obj_t *s_lbl_net_usb_lan_t = NULL;
static lv_obj_t *s_lbl_net_usb_lan_s = NULL;
static lv_obj_t *s_btn_net_usb_drv = NULL;
static lv_obj_t *s_lbl_net_usb_drv_t = NULL;
static lv_obj_t *s_lbl_net_usb_drv_s = NULL;
static lv_obj_t *s_btn_net_usb_host = NULL;
static lv_obj_t *s_lbl_net_usb_host_t = NULL;
static lv_obj_t *s_lbl_net_usb_host_s = NULL;
static lv_obj_t *s_btn_net_radar_wifi = NULL;
static lv_obj_t *s_lbl_net_radar_wifi_t = NULL;
static lv_obj_t *s_lbl_net_radar_wifi_s = NULL;
static lv_obj_t *s_btn_net_ble = NULL;
static lv_obj_t *s_lbl_net_ble_t = NULL;
static lv_obj_t *s_lbl_net_ble_s = NULL;
static lv_obj_t *s_scr_live = NULL;
static lv_obj_t *s_img_live = NULL;
static lv_obj_t *s_lbl_live_hud = NULL;
static lv_obj_t *s_btn_live_act = NULL;
static lv_obj_t *s_scr_py_list = NULL;
static lv_obj_t *s_scr_tinyml_list = NULL;
static lv_obj_t *s_scr_ble = NULL;
static lv_obj_t *s_lbl_ble_status = NULL;
static uint32_t s_ble_ui_sig = 0xFFFFFFFF;
static maix_ble_dev_t s_ble_ui_devs[MAIX_BLE_MAX_DEVS];
static int s_ble_ui_dev_cnt = 0;
static lv_obj_t *s_scr_info = NULL;
static lv_obj_t *s_lbl_info_body = NULL;

static volatile bool s_ui_switch_req = false;
static volatile maix_app_id_t s_ui_switch_target = MAIX_APP_LAUNCHER;
static volatile bool s_frame_dirty = false;
static char s_live_hud_txt[96] = {0};

/* Script paths for Py Apps list */
static char s_script_paths[16][96];
static int s_script_count = 0;

/* Discovered TinyML models + async load request */
static maix_tinyml_entry_t s_tinyml_entries[24];
static int s_tinyml_count = 0;
static volatile bool s_tinyml_load_req = false;
static char s_tinyml_pending_path[128] = {0};
static volatile float s_tinyml_conf_th = 0.45f;

const char *maix_ui_app_name(maix_app_id_t app)
{
    switch (app) {
    case MAIX_APP_LAUNCHER:    return "Launcher";
    case MAIX_APP_CAMERA:      return "Camera";
    case MAIX_APP_FILTERS:     return "CV Filters";
    case MAIX_APP_FACE_AI:     return "Face AI";
    case MAIX_APP_PERSON_AI:   return "Person AI";
    case MAIX_APP_TINYML_LIST: return "TinyML";
    case MAIX_APP_TINYML_LIVE: return "TinyML Live";
    case MAIX_APP_BLOBS:       return "Find Blobs";
    case MAIX_APP_QR:          return "QR Scanner";
    case MAIX_APP_LINE_EDGE:   return "Line/Edge";
    case MAIX_APP_VEC3D:       return "3D Vector";
    case MAIX_APP_RADAR:       return "60GHz Radar";
    case MAIX_APP_PY_APPS:     return "Py Apps";
    case MAIX_APP_PY_LIVE:     return "MaixPy";
    case MAIX_APP_AUDIO:       return "Audio Mic";
    case MAIX_APP_SONIC:       return "SonicCrypt";
    case MAIX_APP_BLE:         return "Bluetooth";
    case MAIX_APP_NETWORK:     return "Network";
    case MAIX_APP_WEB_INFO:    return "Web/Sys";
    default:                   return "Unknown";
    }
}

static void bind_all_indevs_to_group(lv_group_t *g)
{
    s_indev_enc = bsp_display_get_input_dev();
    s_indev_btn = NULL;
    lv_indev_t *indev = lv_indev_get_next(NULL);
    while (indev) {
        lv_indev_type_t tp = lv_indev_get_type(indev);
        if (tp == LV_INDEV_TYPE_ENCODER || tp == LV_INDEV_TYPE_KEYPAD) {
            lv_indev_set_group(indev, g);
            if (indev != s_indev_enc && !s_indev_btn) {
                s_indev_btn = indev;
            }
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

static void update_network_btn_ui(void)
{
    static uint32_t s_last_sig = 0xFFFFFFFF;
    if (!s_btn_network || !s_lbl_network_title || !s_lbl_network_sub) return;
    maix_usb_status_t ust;
    maix_usb_get_status(&ust);
    maix_ble_status_t bst;
    maix_ble_get_status(&bst);
    bool ap = maix_wifi_is_ap_enabled();
    bool uhost = ust.usb_host_mode || maix_radar_is_usb_pinned();
    uint32_t sig = ((uint32_t)ap << 0) | ((uint32_t)ust.lan_enabled << 1) |
                   ((uint32_t)ust.usb_attached << 2) | ((uint32_t)ust.drive_exposed << 3) |
                   ((uint32_t)uhost << 4) | ((uint32_t)bst.connected << 5);
    if (sig == s_last_sig) return;
    s_last_sig = sig;

    lv_label_set_text(s_lbl_network_title, "Network");
    char sub[64];
    snprintf(sub, sizeof(sub), "AP:%s | USB:%s%s%s",
             ap ? "ON" : "OFF",
             uhost ? "HOST" : (ust.lan_enabled ? (ust.usb_attached ? "LAN!" : "LAN") : "OFF"),
             (!uhost && ust.drive_exposed) ? "+DRV" : "",
             bst.connected ? "+BLE" : "");
    lv_label_set_text(s_lbl_network_sub, sub);
    uint32_t col = (ap || ust.lan_up || ust.drive_exposed || bst.connected) ? 0x0F5132 : 0x2D2A32;
    lv_obj_set_style_bg_color(s_btn_network, lv_color_hex(col), 0);
}

static void refresh_network_screen_ui(void)
{
    if (!s_scr_network) return;
    maix_wifi_status_t wst;
    maix_wifi_get_status(&wst);
    maix_usb_status_t ust;
    maix_usb_get_status(&ust);

    if (s_lbl_net_status) {
        char sbuf[192];
        snprintf(sbuf, sizeof(sbuf),
                 "Wi-Fi: %s\n"
                 "USB LAN: http://%s (%s)\n"
                 "Drives: %s (%s%s)",
                 wst.sta_connected ? wst.sta_ip : (wst.ap_enabled ? "AP 192.168.4.1" : "OFF"),
                 ust.lan_ip,
                 ust.lan_enabled ? (ust.usb_attached ? "LINK UP" : "Ready") : "OFF",
                 ust.drive_exposed ? "USB EXT" : "P4 Local",
                 ust.p4_drive_ready ? "P4" : "",
                 (ust.p4_drive_ready && ust.sd_drive_ready) ? "+SD" : (ust.sd_drive_ready ? "SD" : (ust.p4_drive_ready ? "" : "None")));
        lv_label_set_text(s_lbl_net_status, sbuf);
    }

    bool ap = maix_wifi_is_ap_enabled();
    if (s_btn_net_ap && s_lbl_net_ap_t && s_lbl_net_ap_s) {
        lv_label_set_text(s_lbl_net_ap_t, ap ? "WLAN Hotspot: ON" : "WLAN Hotspot: OFF");
        lv_label_set_text(s_lbl_net_ap_s, ap ? "192.168.4.1 (SoftAP)" : "Tap to enable Wi-Fi AP");
        lv_obj_set_style_bg_color(s_btn_net_ap, lv_color_hex(ap ? 0x0F5132 : 0x2D2A32), 0);
    }

    if (s_btn_net_usb_lan && s_lbl_net_usb_lan_t && s_lbl_net_usb_lan_s) {
        lv_label_set_text(s_lbl_net_usb_lan_t, ust.lan_enabled ? "USB LAN Tether: ON" : "USB LAN Tether: OFF");
        lv_label_set_text(s_lbl_net_usb_lan_s,
                          ust.lan_enabled ? "Web IDE http://192.168.7.1" : "Tap for USB Data LAN");
        lv_obj_set_style_bg_color(s_btn_net_usb_lan, lv_color_hex(ust.lan_enabled ? 0x0E4F6E : 0x2D2A32), 0);
    }

    if (s_btn_net_usb_drv && s_lbl_net_usb_drv_t && s_lbl_net_usb_drv_s) {
        lv_label_set_text(s_lbl_net_usb_drv_t,
                          ust.drive_exposed ? "USB Drive (P4+SD): ON" : "USB Drive (P4+SD): OFF");
        lv_label_set_text(s_lbl_net_usb_drv_s,
                          ust.drive_exposed ? "Mounted as External Drives" : "Tap to expose P4 + SD to PC");
        lv_obj_set_style_bg_color(s_btn_net_usb_drv, lv_color_hex(ust.drive_exposed ? 0x7C2D12 : 0x2D2A32), 0);
    }

    bool uhost = maix_radar_is_usb_pinned() || ust.usb_host_mode;
    if (s_btn_net_usb_host && s_lbl_net_usb_host_t && s_lbl_net_usb_host_s) {
        lv_label_set_text(s_lbl_net_usb_host_t,
                          uhost ? "USB Host (60GHz Radar): ON" : "USB Host (60GHz Radar): OFF");
        lv_label_set_text(s_lbl_net_usb_host_s,
                          uhost ? "MR60FDA2 ESPHome on USB 2.0" : "Switch USB 2.0 port to Radar Host");
        lv_obj_set_style_bg_color(s_btn_net_usb_host, lv_color_hex(uhost ? 0x065F46 : 0x2D2A32), 0);
    }

    maix_radar_state_t rst;
    maix_radar_get_state(&rst);
    if (s_btn_net_radar_wifi && s_lbl_net_radar_wifi_t && s_lbl_net_radar_wifi_s) {
        lv_label_set_text(s_lbl_net_radar_wifi_t,
                          rst.wifi_enabled ? "Wi-Fi API (60GHz Radar): ON" : "Wi-Fi API (60GHz Radar): OFF");
        char wsub[48];
        if (rst.wifi_enabled) {
            snprintf(wsub, sizeof(wsub), "API %s:%u", rst.wifi_host, (unsigned)rst.wifi_port);
        } else {
            snprintf(wsub, sizeof(wsub), "ESPHome :6053 (keeps USB-LAN ON)");
        }
        lv_label_set_text(s_lbl_net_radar_wifi_s, wsub);
        lv_obj_set_style_bg_color(s_btn_net_radar_wifi, lv_color_hex(rst.wifi_enabled ? 0x0E5A48 : 0x2D2A32), 0);
    }

    if (s_btn_net_ble && s_lbl_net_ble_t && s_lbl_net_ble_s) {
        maix_ble_status_t bst;
        maix_ble_get_status(&bst);
        if (bst.connected) {
            lv_label_set_text(s_lbl_net_ble_t, "Bluetooth LE: CONNECTED");
            lv_label_set_text(s_lbl_net_ble_s, bst.peer_name[0] ? bst.peer_name : bst.peer_addr);
            lv_obj_set_style_bg_color(s_btn_net_ble, lv_color_hex(0x0F766E), 0);
        } else if (bst.scanning) {
            lv_label_set_text(s_lbl_net_ble_t, "Bluetooth LE: SCANNING");
            lv_label_set_text(s_lbl_net_ble_s, "C6 BLE Scan / Pair / LEA");
            lv_obj_set_style_bg_color(s_btn_net_ble, lv_color_hex(0x155E75), 0);
        } else {
            lv_label_set_text(s_lbl_net_ble_t, "Bluetooth LE");
            lv_label_set_text(s_lbl_net_ble_s, "C6 BLE Scan / Pair / LEA");
            lv_obj_set_style_bg_color(s_btn_net_ble, lv_color_hex(0x1A365D), 0);
        }
    }
}

static void on_network_action_click(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act == 0) {
        maix_wifi_set_ap_enabled(!maix_wifi_is_ap_enabled());
    } else if (act == 1) {
        maix_radar_set_usb_pinned(false);
        maix_usb_set_lan_enabled(!maix_usb_is_lan_enabled());
    } else if (act == 2) {
        maix_radar_set_usb_pinned(false);
        maix_usb_set_drive_mode(!maix_usb_is_drive_exposed());
    } else if (act == 3) {
        maix_radar_set_usb_pinned(!maix_radar_is_usb_pinned());
    } else if (act == 4) {
        if (maix_radar_is_wifi_enabled()) {
            maix_radar_close_wifi();
        } else {
            maix_radar_state_t rst;
            maix_wifi_status_t wst;
            maix_radar_get_state(&rst);
            maix_wifi_get_status(&wst);
            bool has_lan_host = (rst.wifi_host[0] && strcmp(rst.wifi_host, MR60_ESPHOME_DEFAULT_AP_IP) != 0);
            bool join_ap = !(wst.sta_connected && has_lan_host);
            maix_radar_open_wifi(has_lan_host ? rst.wifi_host : MR60_ESPHOME_DEFAULT_AP_IP,
                                 MR60_ESPHOME_API_PORT, join_ap);
        }
    } else if (act == 5) {
        maix_ui_set_app(MAIX_APP_BLE);
        return;
    } else if (act == -1) {
        maix_ui_set_app(MAIX_APP_LAUNCHER);
        return;
    }
    refresh_network_screen_ui();
    update_network_btn_ui();
}

static void on_launcher_item_click(lv_event_t *e)
{
    maix_app_id_t target = (maix_app_id_t)(intptr_t)lv_event_get_user_data(e);
    maix_ui_set_app(target);
}

static void handle_filter_save_reset_confirm(void)
{
    int choice = s_flt_save_cursor;
    if (choice == 0) {
        maix_filter_edit_commit();
        int n = maix_filter_active_count();
        snprintf(s_cam_toast, sizeof(s_cam_toast), "Saved Pipeline (%d ON)", n);
        s_cam_toast_until_us = esp_timer_get_time() + 1800000LL;
    } else if (choice == 1) {
        maix_filter_edit_reset_all();
        snprintf(s_cam_toast, sizeof(s_cam_toast), "All Filters Reset!");
        s_cam_toast_until_us = esp_timer_get_time() + 1800000LL;
    } else {
        snprintf(s_cam_toast, sizeof(s_cam_toast), "Cancelled");
        s_cam_toast_until_us = esp_timer_get_time() + 900000LL;
    }
    s_flt_state = FLT_UI_SELECT_FILTER;
}

static void handle_filter_single_tap(void)
{
    maix_filter_pipeline_t *ep = maix_filter_edit_get();
    maix_filter_id_t fid = (maix_filter_id_t)s_flt_cursor;
    int pcnt = maix_filter_param_count(fid);

    if (s_flt_state == FLT_UI_SELECT_FILTER) {
        /* Turn filter ON if OFF, stay on this filter, and enter parameter selection */
        ep->cfg[fid].enabled = true;
        s_flt_param_idx = 0;
        s_flt_param_dirty = false;
        s_flt_state = FLT_UI_SELECT_PARAM;
        snprintf(s_cam_toast, sizeof(s_cam_toast), "Params: %s", maix_filter_name(fid));
        s_cam_toast_until_us = esp_timer_get_time() + 900000LL;
    } else if (s_flt_state == FLT_UI_SELECT_PARAM) {
        /* Enter live parameter value adjustment */
        if (s_flt_param_idx >= pcnt) {
            s_flt_param_saved_val = ep->cfg[fid].enabled ? 1.0f : 0.0f;
        } else {
            s_flt_param_saved_val = ep->cfg[fid].params[s_flt_param_idx];
        }
        s_flt_param_dirty = false;
        s_flt_state = FLT_UI_EDIT_PARAM;
    } else if (s_flt_state == FLT_UI_EDIT_PARAM) {
        /* Tap saves the currently adjusted parameter */
        if (s_flt_param_idx >= pcnt) {
            s_flt_param_saved_val = ep->cfg[fid].enabled ? 1.0f : 0.0f;
            snprintf(s_cam_toast, sizeof(s_cam_toast), "Saved Active: %s",
                     ep->cfg[fid].enabled ? "ON" : "OFF");
        } else {
            const maix_filter_param_desc_t *d = maix_filter_param_desc(fid, s_flt_param_idx);
            s_flt_param_saved_val = ep->cfg[fid].params[s_flt_param_idx];
            char vb[16];
            maix_filter_format_param(fid, s_flt_param_idx, s_flt_param_saved_val, vb, sizeof(vb));
            snprintf(s_cam_toast, sizeof(s_cam_toast), "Saved %s=%s", d ? d->name : "Param", vb);
        }
        s_flt_param_dirty = false;
        s_cam_toast_until_us = esp_timer_get_time() + 1000000LL;
    } else if (s_flt_state == FLT_UI_SAVE_RESET) {
        handle_filter_save_reset_confirm();
    }
}

static void handle_filter_double_tap(void)
{
    maix_filter_pipeline_t *ep = maix_filter_edit_get();
    maix_filter_id_t fid = (maix_filter_id_t)s_flt_cursor;
    int pcnt = maix_filter_param_count(fid);

    if (s_flt_state == FLT_UI_EDIT_PARAM) {
        /* Revert unsaved value if user did not tap to save, then return to parameter selection */
        if (s_flt_param_dirty) {
            if (s_flt_param_idx >= pcnt) {
                ep->cfg[fid].enabled = (s_flt_param_saved_val >= 0.5f);
            } else {
                ep->cfg[fid].params[s_flt_param_idx] = s_flt_param_saved_val;
            }
            s_flt_param_dirty = false;
        }
        s_flt_state = FLT_UI_SELECT_PARAM;
    } else if (s_flt_state == FLT_UI_SELECT_PARAM) {
        /* Double-tap from parameter selection returns to filter selection menu */
        s_flt_state = FLT_UI_SELECT_FILTER;
    } else if (s_flt_state == FLT_UI_SELECT_FILTER) {
        /* Double-tap from filter selection opens Save / Reset Pipeline menu */
        s_flt_save_cursor = 0;
        s_flt_state = FLT_UI_SAVE_RESET;
    } else if (s_flt_state == FLT_UI_SAVE_RESET) {
        handle_filter_save_reset_confirm();
    }
}

static void trigger_camera_long_press_record(void)
{
    if (maix_cam_is_saving_movie()) {
        snprintf(s_cam_toast, sizeof(s_cam_toast), "Saving movie...");
        s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
        return;
    }
    bool was_rec = maix_cam_is_recording();
    char path[96] = {0};
    if (maix_cam_record_toggle(path, sizeof(path)) == ESP_OK) {
        if (!was_rec) {
            s_rec_ui_start_us = esp_timer_get_time();
            maix_cam_status_t cst;
            maix_cam_get_status(&cst);
            snprintf(s_cam_toast, sizeof(s_cam_toast), "REC %ux%u",
                     (unsigned)cst.rec_w, (unsigned)cst.rec_h);
            s_cam_toast_until_us = esp_timer_get_time() + 1400000LL;
        } else {
            snprintf(s_cam_toast, sizeof(s_cam_toast), "Saving movie...");
            s_cam_toast_until_us = esp_timer_get_time() + 1400000LL;
        }
    } else {
        snprintf(s_cam_toast, sizeof(s_cam_toast), was_rec ? "Save error" : "Rec failed");
        s_cam_toast_until_us = esp_timer_get_time() + 1600000LL;
    }
}

static void on_live_action_press_state(lv_event_t *e)
{
    lv_indev_t *act_indev = lv_indev_active();
    if (s_cur_app != MAIX_APP_CAMERA) return;
    if (act_indev && act_indev == s_indev_btn) return;

    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) {
        s_enc_pressing = true;
        s_enc_long_fired = false;
        s_enc_press_start_us = esp_timer_get_time();
    } else if (code == LV_EVENT_PRESSING) {
        if (s_enc_pressing && !s_enc_long_fired &&
            (esp_timer_get_time() - s_enc_press_start_us) >= 300000LL) {
            s_enc_long_fired = true;
            s_enc_click_cnt = 0;
            trigger_camera_long_press_record();
        }
    } else if (code == LV_EVENT_LONG_PRESSED) {
        if (s_enc_pressing && !s_enc_long_fired) {
            s_enc_long_fired = true;
            s_enc_click_cnt = 0;
            trigger_camera_long_press_record();
        }
        /* Keep LVGL encoder editing mode active so wheel rotation still adjusts Zoom/Exp/ISO */
        if (s_grp) lv_group_set_editing(s_grp, true);
    } else if (code == LV_EVENT_RELEASED) {
        s_enc_pressing = false;
        if (s_grp) lv_group_set_editing(s_grp, true);
    }
}

static void on_live_action_click(lv_event_t *e)
{
    (void)e;
    lv_indev_t *act_indev = lv_indev_active();
    maix_app_id_t app = s_cur_app;
    if (app == MAIX_APP_CAMERA) {
        if (act_indev && act_indev == s_indev_btn) {
            /* Top side button next to display (GPIO 3): cycle Flash-LED OFF -> 100% -> 60% -> 30% */
            int pct = maix_hw_cycle_led_pct();
            snprintf(s_cam_toast, sizeof(s_cam_toast), "Flash LED: %s%d%s",
                     pct == 0 ? "OFF" : "", pct > 0 ? pct : 0, pct > 0 ? "%" : "");
            if (pct == 0) snprintf(s_cam_toast, sizeof(s_cam_toast), "Flash LED: OFF");
            s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
        } else {
            /* Suppress click if this press already triggered the >0.3s movie start/stop */
            if (s_enc_long_fired) {
                s_enc_long_fired = false;
                return;
            }
            /* Top wheel short press (<0.3s): 1x=Hi-Res Photo, 2x=Switch Wheel (Zoom/Exp/ISO), 3x=Auto-Opt */
            s_enc_click_cnt++;
            s_enc_last_click_us = esp_timer_get_time();
            if (s_enc_click_cnt >= 3) {
                s_enc_click_cnt = 0;
                if (s_cam_wheel_mode == CAM_WHEEL_ISO) {
                    maix_cam_iso_auto_eval();
                    s_was_iso_eval = true;
                    snprintf(s_cam_toast, sizeof(s_cam_toast), "Auto ISO Eval...");
                } else {
                    maix_cam_exposure_auto_eval();
                    s_was_exp_eval = true;
                    snprintf(s_cam_toast, sizeof(s_cam_toast), "Auto Exposure Eval...");
                }
                s_cam_toast_until_us = esp_timer_get_time() + 1800000LL;
            }
        }
    } else if (app == MAIX_APP_FILTERS) {
        if (act_indev && act_indev == s_indev_btn) {
            /* Top side button (GPIO 3): cycle Flash LED */
            int pct = maix_hw_cycle_led_pct();
            if (pct == 0) snprintf(s_cam_toast, sizeof(s_cam_toast), "Flash LED: OFF");
            else snprintf(s_cam_toast, sizeof(s_cam_toast), "Flash LED: %d%%", pct);
            s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
        } else {
            /* Top wheel press (GPIO 2): 1x=Select/Edit/Save Param, 2x=Back / Save-Reset Pipeline */
            s_enc_click_cnt++;
            s_enc_last_click_us = esp_timer_get_time();
            if (s_enc_click_cnt >= 2) {
                s_enc_click_cnt = 0;
                handle_filter_double_tap();
            }
        }
    } else if (app == MAIX_APP_TINYML_LIVE) {
        if (act_indev && act_indev == s_indev_btn) {
            int pct = maix_hw_cycle_led_pct();
            if (pct == 0) snprintf(s_cam_toast, sizeof(s_cam_toast), "Flash LED: OFF");
            else snprintf(s_cam_toast, sizeof(s_cam_toast), "Flash LED: %d%%", pct);
            s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
        } else {
            maix_tinyml_status_t st;
            maix_tinyml_get_status(&st);
            maix_tinyml_task_t nxt = MAIX_TINYML_TASK_CLASSIFY;
            if (st.task == MAIX_TINYML_TASK_CLASSIFY) nxt = MAIX_TINYML_TASK_DETECT;
            else if (st.task == MAIX_TINYML_TASK_DETECT) nxt = MAIX_TINYML_TASK_RAW;
            maix_tinyml_set_task(nxt);
            snprintf(s_cam_toast, sizeof(s_cam_toast), "Task: %s", maix_tinyml_task_name(nxt));
            s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
        }
    } else if (app == MAIX_APP_BLOBS) {
        s_sub_mode = (s_sub_mode + 1) & 3;
    } else if (app == MAIX_APP_LINE_EDGE) {
        s_sub_mode = (s_sub_mode + 1) % 3;
    } else if (app == MAIX_APP_VEC3D) {
        if (act_indev && act_indev == s_indev_btn) {
            /* Top side button (GPIO 3): Save Three.js (.three.json) + glTF 2.0 (.gltf) */
            char path[96] = {0};
            if (maix_vec3d_save_files(path, sizeof(path)) == ESP_OK) {
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Saved 3D glTF+JSON!");
            } else {
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Save 3D failed");
            }
            s_cam_toast_until_us = esp_timer_get_time() + 1500000LL;
        } else {
            /* Top wheel press (GPIO 2): toggle SCAN (2nd-deriv SfM) <-> 3D VIEW */
            maix_vec3d_mode_t nxt = (maix_vec3d_get_mode() == MAIX_VEC3D_MODE_SCAN)
                                    ? MAIX_VEC3D_MODE_VIEW : MAIX_VEC3D_MODE_SCAN;
            maix_vec3d_set_mode(nxt);
            snprintf(s_cam_toast, sizeof(s_cam_toast),
                     nxt == MAIX_VEC3D_MODE_VIEW ? "3D VIEW (Wheel=Orbit)" : "SCAN (Move cam for 3D)");
            s_cam_toast_until_us = esp_timer_get_time() + 1400000LL;
        }
    } else if (app == MAIX_APP_RADAR) {
        if (act_indev && act_indev == s_indev_btn) {
            /* Top side button (GPIO 3): Clear latched Fall Alarm */
            maix_radar_clear_fall();
            snprintf(s_cam_toast, sizeof(s_cam_toast), "Cleared Fall Alarm");
            s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
        } else {
            /* Top wheel press (GPIO 2): Cycle Fusion HUD -> Polar Scope -> Waveforms */
            s_sub_mode = (s_sub_mode + 1) % MAIX_RADAR_VIEW_COUNT;
            static const char *const k_vnames[3] = { "Cam + Radar HUD", "60GHz Polar Scope", "Live Waveforms" };
            snprintf(s_cam_toast, sizeof(s_cam_toast), "View: %s", k_vnames[s_sub_mode]);
            s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
        }
    } else if (app == MAIX_APP_AUDIO) {
        char path[96];
        snprintf(path, sizeof(path), "%s/%s", maix_hw_storage_root(),
                 maix_hw_sd_mounted() ? "recordings/mic_clip.wav" : "mic_clip.wav");
        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Recording 2s WAV...");
        maix_hw_mic_record_wav(path, 2000);
        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Saved mic_clip.wav");
    } else if (app == MAIX_APP_SONIC) {
        if (act_indev && act_indev == s_indev_btn) {
            /* Top side button (GPIO 3): toggle IMAGE 24x24 <-> TEXT mode */
            maix_sonic_toggle_mode(s_cam_toast, sizeof(s_cam_toast));
        } else {
            /* Top wheel click (GPIO 2): Encrypt current TX Camera/Art/Text -> WAV */
            maix_sonic_encrypt_to_wav(s_cam_toast, sizeof(s_cam_toast));
        }
        s_cam_toast_until_us = esp_timer_get_time() + 1400000LL;
    } else if (app == MAIX_APP_PY_LIVE) {
        maix_py_stop();
        maix_ui_set_app(MAIX_APP_LAUNCHER);
    } else {
        maix_hw_cycle_led_pct();
    }
    if (s_grp) lv_group_set_editing(s_grp, true);
}

static void on_live_key(lv_event_t *e)
{
    uint32_t key = lv_event_get_key(e);
    lv_indev_t *act_indev = lv_indev_active();

    if (s_cur_app == MAIX_APP_CAMERA) {
        if (act_indev && act_indev == s_indev_btn) {
            if (key == LV_KEY_LEFT) {
                /* Middle side button (GPIO 4): cycle all MaixCAM2 / K230 live filters */
                maix_filter_id_t nf = maix_cam_filter_step(+1);
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Filter: %s", maix_filter_name(nf));
                s_cam_toast_until_us = esp_timer_get_time() + 1400000LL;
            } else if (key == LV_KEY_RIGHT) {
                /* Lower side button (GPIO 5): cycle 2-step AI resolution enhancement on zoom (OFF -> FAST -> HQ) */
                maix_cam_sr_mode_t m = (maix_cam_sr_mode_t)((maix_cam_get_sr_mode() + 1) % MAIX_CAM_SR_COUNT);
                maix_cam_set_sr_mode(m);
                snprintf(s_cam_toast, sizeof(s_cam_toast), "AI Zoom SR: %s", maix_cam_sr_mode_name(m));
                s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
            }
        } else {
            /* Top wheel rotation (GPIO 48/47): Zoom -> Exposure -> ISO */
            if (s_cam_wheel_mode == CAM_WHEEL_EXP) {
                if (key == LV_KEY_RIGHT || key == LV_KEY_UP) maix_cam_exposure_step(+1);
                else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) maix_cam_exposure_step(-1);
            } else if (s_cam_wheel_mode == CAM_WHEEL_ISO) {
                if (key == LV_KEY_RIGHT || key == LV_KEY_UP) maix_cam_iso_step(+1);
                else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) maix_cam_iso_step(-1);
                char ib[16];
                maix_cam_format_iso(maix_cam_get_iso(), maix_cam_is_iso_manual(), ib, sizeof(ib));
                snprintf(s_cam_toast, sizeof(s_cam_toast), "ISO: %s", ib);
                s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
            } else {
                if (key == LV_KEY_RIGHT || key == LV_KEY_UP) maix_cam_zoom_step(+1);
                else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) maix_cam_zoom_step(-1);
            }
        }
    } else if (s_cur_app == MAIX_APP_FILTERS) {
        maix_filter_pipeline_t *ep = maix_filter_edit_get();
        if (act_indev && act_indev == s_indev_btn) {
            if (key == LV_KEY_LEFT) {
                /* Middle side button (GPIO 4): quick toggle current filter ON/OFF */
                maix_filter_id_t fid = (maix_filter_id_t)s_flt_cursor;
                ep->cfg[fid].enabled = !ep->cfg[fid].enabled;
                snprintf(s_cam_toast, sizeof(s_cam_toast), "%s: %s",
                         maix_filter_name(fid), ep->cfg[fid].enabled ? "ON" : "OFF");
                s_cam_toast_until_us = esp_timer_get_time() + 1100000LL;
            } else if (key == LV_KEY_RIGHT) {
                /* Lower side button (GPIO 5): snap full-res filtered photo asynchronously */
                if (!s_cam_photo_req) {
                    maix_cam_status_t cst;
                    maix_cam_get_status(&cst);
                    uint16_t pw = (cst.sensor_w >= 16) ? (uint16_t)(cst.sensor_w & ~15u) : MAIX_CAM_W;
                    uint16_t ph = (cst.sensor_h >= 8)  ? (uint16_t)(cst.sensor_h & ~7u)  : MAIX_CAM_H;
                    snprintf(s_cam_toast, sizeof(s_cam_toast), "Saving %ux%u...", (unsigned)pw, (unsigned)ph);
                    s_cam_toast_until_us = esp_timer_get_time() + 12000000LL;
                    s_cam_photo_req = true;
                }
            }
        } else {
            int dir = 0;
            if (key == LV_KEY_RIGHT || key == LV_KEY_UP) dir = +1;
            else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) dir = -1;
            if (dir != 0) {
                if (s_flt_state == FLT_UI_SELECT_FILTER) {
                    int n = (int)MAIX_FLT_COUNT - 1;
                    int idx = (s_flt_cursor - 1 + dir + n) % n;
                    s_flt_cursor = idx + 1;
                } else if (s_flt_state == FLT_UI_SELECT_PARAM) {
                    maix_filter_id_t fid = (maix_filter_id_t)s_flt_cursor;
                    int total = maix_filter_param_count(fid) + 1; /* +1 for Active ON/OFF */
                    s_flt_param_idx = (s_flt_param_idx + dir + total) % total;
                } else if (s_flt_state == FLT_UI_EDIT_PARAM) {
                    maix_filter_id_t fid = (maix_filter_id_t)s_flt_cursor;
                    int pcnt = maix_filter_param_count(fid);
                    if (s_flt_param_idx >= pcnt) {
                        ep->cfg[fid].enabled = !ep->cfg[fid].enabled;
                        s_flt_param_dirty = ((ep->cfg[fid].enabled ? 1.0f : 0.0f) != s_flt_param_saved_val);
                    } else {
                        const maix_filter_param_desc_t *d = maix_filter_param_desc(fid, s_flt_param_idx);
                        if (d) {
                            float v = ep->cfg[fid].params[s_flt_param_idx] + (float)dir * d->step;
                            if (v < d->min_val) v = d->min_val;
                            if (v > d->max_val) v = d->max_val;
                            if (d->is_int || d->is_bool) v = floorf(v + 0.5f);
                            ep->cfg[fid].params[s_flt_param_idx] = v;
                            s_flt_param_dirty = (fabsf(v - s_flt_param_saved_val) > 1e-4f);
                        }
                    }
                } else if (s_flt_state == FLT_UI_SAVE_RESET) {
                    s_flt_save_cursor = (s_flt_save_cursor + dir + 3) % 3;
                }
            }
        }
    } else if (s_cur_app == MAIX_APP_TINYML_LIVE) {
        float c = s_tinyml_conf_th;
        if (key == LV_KEY_RIGHT || key == LV_KEY_UP) c += 0.05f;
        else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) c -= 0.05f;
        if (c < 0.15f) c = 0.15f;
        if (c > 0.90f) c = 0.90f;
        s_tinyml_conf_th = c;
        snprintf(s_cam_toast, sizeof(s_cam_toast), "Conf Thr: %.2f", c);
        s_cam_toast_until_us = esp_timer_get_time() + 1000000LL;
    } else if (s_cur_app == MAIX_APP_BLOBS) {
        if (key == LV_KEY_RIGHT || key == LV_KEY_UP) s_sub_mode = (s_sub_mode + 1) & 3;
        else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) s_sub_mode = (s_sub_mode + 3) & 3;
    } else if (s_cur_app == MAIX_APP_LINE_EDGE) {
        if (key == LV_KEY_RIGHT || key == LV_KEY_UP) s_sub_mode = (s_sub_mode + 1) % 3;
        else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) s_sub_mode = (s_sub_mode + 2) % 3;
    } else if (s_cur_app == MAIX_APP_VEC3D) {
        bool in_view = (maix_vec3d_get_mode() == MAIX_VEC3D_MODE_VIEW);
        if (act_indev && act_indev == s_indev_btn) {
            if (key == LV_KEY_LEFT) {
                /* Middle side button (GPIO 4): Reset scan OR toggle Visual-Gyro/IMU in 3D view */
                if (in_view) {
                    bool vg = !maix_vec3d_get_visual_gyro();
                    maix_vec3d_set_visual_gyro(vg);
                    snprintf(s_cam_toast, sizeof(s_cam_toast), "Visual Gyro: %s", vg ? "ON" : "OFF");
                } else {
                    maix_vec3d_reset();
                    snprintf(s_cam_toast, sizeof(s_cam_toast), "Reset 3D Nodes");
                }
                s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
            } else if (key == LV_KEY_RIGHT) {
                /* Lower side button (GPIO 5): Wireframe-only in SCAN OR pitch step in 3D view */
                if (in_view) {
                    maix_vec3d_orbit_delta(0.0f, 15.0f);
                } else {
                    bool wf = !maix_vec3d_get_wireframe_only();
                    maix_vec3d_set_wireframe_only(wf);
                    snprintf(s_cam_toast, sizeof(s_cam_toast), wf ? "Pure Vector View" : "RGB + Vector View");
                    s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
                }
            }
        } else {
            /* Top wheel: Orbit Yaw in 3D VIEW, or adjust top-N node count in SCAN */
            if (in_view) {
                if (key == LV_KEY_RIGHT || key == LV_KEY_UP) maix_vec3d_orbit_delta(12.0f, 0.0f);
                else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) maix_vec3d_orbit_delta(-12.0f, 0.0f);
            } else {
                if (key == LV_KEY_RIGHT || key == LV_KEY_UP) maix_vec3d_step_target_nodes(+1);
                else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) maix_vec3d_step_target_nodes(-1);
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Top-N Nodes: %d", maix_vec3d_get_target_nodes());
                s_cam_toast_until_us = esp_timer_get_time() + 1000000LL;
            }
        }
    } else if (s_cur_app == MAIX_APP_RADAR) {
        if (act_indev && act_indev == s_indev_btn) {
            if (key == LV_KEY_LEFT) {
                /* Middle side button (GPIO 4): Re-probe USB MR60FDA2 */
                maix_radar_request_reconnect();
                snprintf(s_cam_toast, sizeof(s_cam_toast), "USB Re-probing MR60FDA2...");
                s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
            } else if (key == LV_KEY_RIGHT) {
                /* Lower side button (GPIO 5): Save Radar/Fusion JPEG snapshot */
                char path[96] = {0};
                if (maix_cam_capture_photo(path, sizeof(path)) == ESP_OK) {
                    snprintf(s_cam_toast, sizeof(s_cam_toast), "Saved Radar Snapshot!");
                } else {
                    snprintf(s_cam_toast, sizeof(s_cam_toast), "Snapshot failed");
                }
                s_cam_toast_until_us = esp_timer_get_time() + 1200000LL;
            }
        } else {
            /* Top rotary wheel: Adjust Radar Range Scale (1.5m <-> 3.0m <-> 6.0m) */
            int cm = maix_radar_get_scale_cm();
            if (key == LV_KEY_RIGHT || key == LV_KEY_UP) cm = maix_radar_step_scale(+1);
            else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) cm = maix_radar_step_scale(-1);
            snprintf(s_cam_toast, sizeof(s_cam_toast), "Radar Scale: %.1f m", cm / 100.0f);
            s_cam_toast_until_us = esp_timer_get_time() + 1000000LL;
        }
    } else if (s_cur_app == MAIX_APP_SONIC) {
        if (act_indev && act_indev == s_indev_btn) {
            if (key == LV_KEY_LEFT) {
                /* Middle side button (GPIO 4): Loopback acoustic test */
                maix_sonic_trigger_loopback(s_cam_toast, sizeof(s_cam_toast));
            } else if (key == LV_KEY_RIGHT) {
                /* Lower side button (GPIO 5): Cycle AES-128 Key */
                maix_sonic_cycle_key(s_cam_toast, sizeof(s_cam_toast));
            }
            s_cam_toast_until_us = esp_timer_get_time() + 1300000LL;
        } else {
            int dir = 0;
            if (key == LV_KEY_RIGHT || key == LV_KEY_UP) dir = +1;
            else if (key == LV_KEY_LEFT || key == LV_KEY_DOWN) dir = -1;
            if (dir != 0) {
                maix_sonic_step_source(dir, s_cam_toast, sizeof(s_cam_toast));
                s_cam_toast_until_us = esp_timer_get_time() + 1000000LL;
            }
        }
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

static void on_tinyml_click(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0) {
        maix_ui_set_app(MAIX_APP_LAUNCHER);
        return;
    }
    if (idx < s_tinyml_count) {
        maix_ui_launch_tinyml(s_tinyml_entries[idx].path);
    }
}

static void on_ble_action_click(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act == -1) {
        maix_ble_scan_stop();
        maix_ui_set_app(MAIX_APP_NETWORK);
    } else if (act == -2) {
        maix_ble_scan_start(8000);
        s_ble_ui_sig = 0xFFFFFFFF;
    } else if (act == -3) {
        maix_ble_disconnect();
        s_ble_ui_sig = 0xFFFFFFFF;
    } else if (act == -4) {
        maix_ble_volume_step(+1);
    } else if (act == -5) {
        maix_ble_volume_step(-1);
    } else if (act == -6) {
        maix_ble_toggle_mute();
    } else if (act >= 0 && act < s_ble_ui_dev_cnt) {
        maix_ble_connect(s_ble_ui_devs[act].addr_str, s_ble_ui_devs[act].addr_type);
        s_ble_ui_sig = 0xFFFFFFFF;
    }
}

static void populate_ble_screen(void)
{
    if (s_scr_ble) {
        lv_obj_delete(s_scr_ble);
        s_scr_ble = NULL;
        s_lbl_ble_status = NULL;
    }
    s_scr_ble = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_ble, lv_color_hex(0x0B1020), 0);
    lv_obj_set_style_pad_all(s_scr_ble, 6, 0);
    lv_obj_set_style_pad_row(s_scr_ble, 5, 0);
    lv_obj_set_flex_flow(s_scr_ble, LV_FLEX_FLOW_COLUMN);

    lv_obj_t *hdr = lv_label_create(s_scr_ble);
    lv_label_set_text(hdr, "Bluetooth LE (C6)");
    lv_obj_set_style_text_color(hdr, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_16, 0);

    s_lbl_ble_status = lv_label_create(s_scr_ble);
    lv_obj_set_width(s_lbl_ble_status, 224);
    lv_obj_set_style_text_color(s_lbl_ble_status, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_font(s_lbl_ble_status, &lv_font_montserrat_12, 0);

    maix_ble_status_t bst;
    maix_ble_get_status(&bst);
    char sbuf[160];
    snprintf(sbuf, sizeof(sbuf), "%s\nNote: C6 is BLE-only (no Classic A2DP)", bst.status);
    lv_label_set_text(s_lbl_ble_status, sbuf);

    /* Scan button */
    lv_obj_t *bscan = lv_button_create(s_scr_ble);
    lv_obj_set_width(bscan, 224);
    style_btn(bscan, bst.scanning ? 0x155E75 : 0x0F766E);
    lv_obj_t *lscan = lv_label_create(bscan);
    lv_label_set_text(lscan, bst.scanning ? "Scanning BLE..." : "Scan BLE Devices");
    lv_obj_set_style_text_color(lscan, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(bscan, on_ble_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)-2);

    if (bst.connected) {
        if (bst.has_vcs) {
            static const char *vlbls[3] = {"Vol + (LEA VCS)", "Vol - (LEA VCS)", "Mute Toggle (VCS)"};
            static const int vacts[3] = {-4, -5, -6};
            for (int i = 0; i < 3; i++) {
                lv_obj_t *vb = lv_button_create(s_scr_ble);
                lv_obj_set_width(vb, 224);
                style_btn(vb, 0x1E3A5F);
                lv_obj_t *vl = lv_label_create(vb);
                lv_label_set_text(vl, vlbls[i]);
                lv_obj_set_style_text_color(vl, lv_color_hex(0xFFFFFF), 0);
                lv_obj_add_event_cb(vb, on_ble_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)vacts[i]);
            }
        }
        lv_obj_t *bdisc = lv_button_create(s_scr_ble);
        lv_obj_set_width(bdisc, 224);
        style_btn(bdisc, 0x7F1D1D);
        lv_obj_t *ldisc = lv_label_create(bdisc);
        char dbuf[48];
        snprintf(dbuf, sizeof(dbuf), "Disconnect %.20s", bst.peer_name[0] ? bst.peer_name : bst.peer_addr);
        lv_label_set_text(ldisc, dbuf);
        lv_obj_set_style_text_color(ldisc, lv_color_hex(0xFFFFFF), 0);
        lv_obj_add_event_cb(bdisc, on_ble_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)-3);
    }

    s_ble_ui_dev_cnt = maix_ble_get_devices(s_ble_ui_devs, MAIX_BLE_MAX_DEVS);
    int show = s_ble_ui_dev_cnt < 10 ? s_ble_ui_dev_cnt : 10;
    for (int i = 0; i < show; i++) {
        lv_obj_t *btn = lv_button_create(s_scr_ble);
        lv_obj_set_width(btn, 224);
        style_btn(btn, s_ble_ui_devs[i].is_le_audio ? 0x1E4D5C : 0x1E293B);
        lv_obj_t *lbl = lv_label_create(btn);
        char line[64];
        snprintf(line, sizeof(line), "%s%.18s (%ddB)",
                 s_ble_ui_devs[i].is_le_audio ? "[LEA] " : (s_ble_ui_devs[i].is_hid ? "[HID] " : ""),
                 s_ble_ui_devs[i].name, (int)s_ble_ui_devs[i].rssi);
        lv_label_set_text(lbl, line);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, 0);
        lv_obj_add_event_cb(btn, on_ble_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }

    lv_obj_t *back = lv_button_create(s_scr_ble);
    lv_obj_set_width(back, 224);
    style_btn(back, 0x3D2645);
    lv_obj_t *bl = lv_label_create(back);
    lv_label_set_text(bl, "< Back to Network");
    lv_obj_set_style_text_color(bl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(back, on_ble_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)-1);

    s_ble_ui_sig = ((uint32_t)bst.connected << 24) | ((uint32_t)bst.scanning << 23) |
                   ((uint32_t)bst.has_vcs << 22) | (uint32_t)(s_ble_ui_dev_cnt & 0xFFFF);
}

static void on_info_action_click(lv_event_t *e)
{
    int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (act == 0) {
        maix_hw_cycle_led_pct();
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
        {"CV Filters",    "27 Maix2 / K230 Filters",MAIX_APP_FILTERS,   0x3D2645},
        {"TinyML Models", "ESP-DL + TFLite SD/ROM", MAIX_APP_TINYML_LIST,0x264653},
        {"QR Scanner",    "Finder + CommProtocol",  MAIX_APP_QR,        0x3B3355},
        {"3D Vector SfM", "2nd-Deriv -> 3D ThreeJS", MAIX_APP_VEC3D,    0x1B4965},
        {"60GHz Radar",   "MR60FDA2 Scope+Cam HUD", MAIX_APP_RADAR,     0x0E5A48},
        {"Py Apps",       "Run MaixPy v4 Scripts",  MAIX_APP_PY_APPS,   0x1E4620},
        {"SonicCrypt",    "AES Sine Txt+Img Modem", MAIX_APP_SONIC,     0x134E4A},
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

    /* Lowest menu item: Network (WLAN Hotspot + USB Data LAN Tethering + USB External Drive P4+SD) */
    s_btn_network = lv_button_create(list);
    lv_obj_set_width(s_btn_network, 224);
    style_btn(s_btn_network, 0x0F5132);
    lv_obj_set_flex_flow(s_btn_network, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_btn_network, 2, 0);

    s_lbl_network_title = lv_label_create(s_btn_network);
    lv_obj_set_style_text_color(s_lbl_network_title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_network_title, &lv_font_montserrat_16, 0);

    s_lbl_network_sub = lv_label_create(s_btn_network);
    lv_obj_set_style_text_color(s_lbl_network_sub, lv_color_hex(0xB8C7E0), 0);
    lv_obj_set_style_text_font(s_lbl_network_sub, &lv_font_montserrat_12, 0);

    update_network_btn_ui();
    lv_obj_add_event_cb(s_btn_network, on_launcher_item_click, LV_EVENT_CLICKED, (void *)(intptr_t)MAIX_APP_NETWORK);

    lv_obj_set_user_data(s_scr_launcher, list);
}

static void build_network_screen(void)
{
    s_scr_network = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_network, lv_color_hex(0x0B1020), 0);
    lv_obj_set_style_pad_all(s_scr_network, 6, 0);
    lv_obj_set_style_pad_row(s_scr_network, 6, 0);
    lv_obj_set_flex_flow(s_scr_network, LV_FLEX_FLOW_COLUMN);

    lv_obj_t *hdr = lv_label_create(s_scr_network);
    lv_label_set_text(hdr, "Network / BLE / USB");
    lv_obj_set_style_text_color(hdr, lv_color_hex(0x00F5D4), 0);
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_16, 0);

    s_lbl_net_status = lv_label_create(s_scr_network);
    lv_obj_set_width(s_lbl_net_status, 224);
    lv_obj_set_style_text_color(s_lbl_net_status, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_font(s_lbl_net_status, &lv_font_montserrat_12, 0);

    /* 1. WLAN Hotspot (Access Point) */
    s_btn_net_ap = lv_button_create(s_scr_network);
    lv_obj_set_width(s_btn_net_ap, 224);
    style_btn(s_btn_net_ap, 0x0F5132);
    lv_obj_set_flex_flow(s_btn_net_ap, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_btn_net_ap, 2, 0);
    s_lbl_net_ap_t = lv_label_create(s_btn_net_ap);
    lv_obj_set_style_text_color(s_lbl_net_ap_t, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_net_ap_t, &lv_font_montserrat_14, 0);
    s_lbl_net_ap_s = lv_label_create(s_btn_net_ap);
    lv_obj_set_style_text_color(s_lbl_net_ap_s, lv_color_hex(0xB8C7E0), 0);
    lv_obj_set_style_text_font(s_lbl_net_ap_s, &lv_font_montserrat_12, 0);
    lv_obj_add_event_cb(s_btn_net_ap, on_network_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)0);

    /* 2. USB Data LAN Tethering (CDC-NCM 192.168.7.1 Web IDE Server) */
    s_btn_net_usb_lan = lv_button_create(s_scr_network);
    lv_obj_set_width(s_btn_net_usb_lan, 224);
    style_btn(s_btn_net_usb_lan, 0x0E4F6E);
    lv_obj_set_flex_flow(s_btn_net_usb_lan, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_btn_net_usb_lan, 2, 0);
    s_lbl_net_usb_lan_t = lv_label_create(s_btn_net_usb_lan);
    lv_obj_set_style_text_color(s_lbl_net_usb_lan_t, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_net_usb_lan_t, &lv_font_montserrat_14, 0);
    s_lbl_net_usb_lan_s = lv_label_create(s_btn_net_usb_lan);
    lv_obj_set_style_text_color(s_lbl_net_usb_lan_s, lv_color_hex(0xB8C7E0), 0);
    lv_obj_set_style_text_font(s_lbl_net_usb_lan_s, &lv_font_montserrat_12, 0);
    lv_obj_add_event_cb(s_btn_net_usb_lan, on_network_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)1);

    /* 3. USB External Drive Switch (P4 Internal Flash + microSD Card) */
    s_btn_net_usb_drv = lv_button_create(s_scr_network);
    lv_obj_set_width(s_btn_net_usb_drv, 224);
    style_btn(s_btn_net_usb_drv, 0x2D2A32);
    lv_obj_set_flex_flow(s_btn_net_usb_drv, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_btn_net_usb_drv, 2, 0);
    s_lbl_net_usb_drv_t = lv_label_create(s_btn_net_usb_drv);
    lv_obj_set_style_text_color(s_lbl_net_usb_drv_t, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_net_usb_drv_t, &lv_font_montserrat_14, 0);
    s_lbl_net_usb_drv_s = lv_label_create(s_btn_net_usb_drv);
    lv_obj_set_style_text_color(s_lbl_net_usb_drv_s, lv_color_hex(0xB8C7E0), 0);
    lv_obj_set_style_text_font(s_lbl_net_usb_drv_s, &lv_font_montserrat_12, 0);
    lv_obj_add_event_cb(s_btn_net_usb_drv, on_network_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)2);

    /* 4. USB Host Mode for 60GHz MR60FDA2 Radar on USB 2.0 OTG */
    s_btn_net_usb_host = lv_button_create(s_scr_network);
    lv_obj_set_width(s_btn_net_usb_host, 224);
    style_btn(s_btn_net_usb_host, 0x2D2A32);
    lv_obj_set_flex_flow(s_btn_net_usb_host, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_btn_net_usb_host, 2, 0);
    s_lbl_net_usb_host_t = lv_label_create(s_btn_net_usb_host);
    lv_obj_set_style_text_color(s_lbl_net_usb_host_t, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_net_usb_host_t, &lv_font_montserrat_14, 0);
    s_lbl_net_usb_host_s = lv_label_create(s_btn_net_usb_host);
    lv_obj_set_style_text_color(s_lbl_net_usb_host_s, lv_color_hex(0xB8C7E0), 0);
    lv_obj_set_style_text_font(s_lbl_net_usb_host_s, &lv_font_montserrat_12, 0);
    lv_obj_add_event_cb(s_btn_net_usb_host, on_network_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)3);

    /* 5. Wi-Fi ESPHome Native API (:6053) for Seeed MR60FDA2 V2.1 */
    s_btn_net_radar_wifi = lv_button_create(s_scr_network);
    lv_obj_set_width(s_btn_net_radar_wifi, 224);
    style_btn(s_btn_net_radar_wifi, 0x2D2A32);
    lv_obj_set_flex_flow(s_btn_net_radar_wifi, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_btn_net_radar_wifi, 2, 0);
    s_lbl_net_radar_wifi_t = lv_label_create(s_btn_net_radar_wifi);
    lv_obj_set_style_text_color(s_lbl_net_radar_wifi_t, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_net_radar_wifi_t, &lv_font_montserrat_14, 0);
    s_lbl_net_radar_wifi_s = lv_label_create(s_btn_net_radar_wifi);
    lv_obj_set_style_text_color(s_lbl_net_radar_wifi_s, lv_color_hex(0xB8C7E0), 0);
    lv_obj_set_style_text_font(s_lbl_net_radar_wifi_s, &lv_font_montserrat_12, 0);
    lv_obj_add_event_cb(s_btn_net_radar_wifi, on_network_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)4);

    /* 6. Bluetooth LE (C6 BLE Scan / Pair / LEA) */
    s_btn_net_ble = lv_button_create(s_scr_network);
    lv_obj_set_width(s_btn_net_ble, 224);
    style_btn(s_btn_net_ble, 0x1A365D);
    lv_obj_set_flex_flow(s_btn_net_ble, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_btn_net_ble, 2, 0);
    s_lbl_net_ble_t = lv_label_create(s_btn_net_ble);
    lv_obj_set_style_text_color(s_lbl_net_ble_t, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_lbl_net_ble_t, &lv_font_montserrat_14, 0);
    s_lbl_net_ble_s = lv_label_create(s_btn_net_ble);
    lv_obj_set_style_text_color(s_lbl_net_ble_s, lv_color_hex(0xB8C7E0), 0);
    lv_obj_set_style_text_font(s_lbl_net_ble_s, &lv_font_montserrat_12, 0);
    lv_obj_add_event_cb(s_btn_net_ble, on_network_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)5);

    /* 7. Back */
    lv_obj_t *back = lv_button_create(s_scr_network);
    lv_obj_set_width(back, 224);
    style_btn(back, 0x3D2645);
    lv_obj_t *bl = lv_label_create(back);
    lv_label_set_text(bl, "< Back to Launcher");
    lv_obj_set_style_text_color(bl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(back, on_network_action_click, LV_EVENT_CLICKED, (void *)(intptr_t)-1);

    refresh_network_screen_ui();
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

    /* Focusable action overlay (SCROLLABLE so LVGL 9 encoder editing mode delivers LEFT/RIGHT keys!) */
    s_btn_live_act = lv_button_create(s_scr_live);
    lv_obj_add_flag(s_btn_live_act, LV_OBJ_FLAG_SCROLLABLE);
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

    lv_obj_add_event_cb(s_btn_live_act, on_live_action_press_state, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(s_btn_live_act, on_live_action_press_state, LV_EVENT_PRESSING, NULL);
    lv_obj_add_event_cb(s_btn_live_act, on_live_action_press_state, LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_event_cb(s_btn_live_act, on_live_action_press_state, LV_EVENT_RELEASED, NULL);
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
    const char *dirs[3] = {MAIX_SD_ROOT "/scripts", MAIX_P4_DISK_ROOT "/scripts", MAIX_SPIFFS_ROOT};
    for (int d = 0; d < 3; d++) {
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

static void populate_tinyml_list_screen(void)
{
    if (s_scr_tinyml_list) {
        lv_obj_delete(s_scr_tinyml_list);
        s_scr_tinyml_list = NULL;
    }
    s_scr_tinyml_list = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_tinyml_list, lv_color_hex(0x0B1020), 0);
    lv_obj_set_style_pad_all(s_scr_tinyml_list, 6, 0);
    lv_obj_set_style_pad_row(s_scr_tinyml_list, 6, 0);
    lv_obj_set_flex_flow(s_scr_tinyml_list, LV_FLEX_FLOW_COLUMN);

    lv_obj_t *hdr = lv_label_create(s_scr_tinyml_list);
    lv_label_set_text(hdr, "TinyML Models (ESP-DL/TFLM)");
    lv_obj_set_style_text_color(hdr, lv_color_hex(0x00F5D4), 0);
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_14, 0);

    s_tinyml_count = maix_tinyml_list_models(s_tinyml_entries, 24);
    for (int i = 0; i < s_tinyml_count; i++) {
        const maix_tinyml_entry_t *e = &s_tinyml_entries[i];
        lv_obj_t *btn = lv_button_create(s_scr_tinyml_list);
        lv_obj_set_width(btn, 224);
        uint32_t col = 0x1D4D4F;
        if (e->backend == MAIX_TINYML_BACKEND_TFLM) col = 0x2B4162;
        else if (e->backend == MAIX_TINYML_BACKEND_ESPDL) col = 0x1E4620;
        style_btn(btn, col);
        lv_obj_set_flex_flow(btn, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_style_pad_row(btn, 2, 0);

        lv_obj_t *l1 = lv_label_create(btn);
        lv_label_set_text(l1, e->name);
        lv_obj_set_style_text_color(l1, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_text_font(l1, &lv_font_montserrat_14, 0);

        char sub[64];
        if (e->size_kb > 0) {
            snprintf(sub, sizeof(sub), "[%s] %s (%lu KB)",
                     maix_tinyml_backend_name(e->backend),
                     maix_tinyml_task_name(e->task),
                     (unsigned long)e->size_kb);
        } else {
            snprintf(sub, sizeof(sub), "[%s] %s",
                     maix_tinyml_backend_name(e->backend),
                     maix_tinyml_task_name(e->task));
        }
        lv_obj_t *l2 = lv_label_create(btn);
        lv_label_set_text(l2, sub);
        lv_obj_set_style_text_color(l2, lv_color_hex(0xB8C7E0), 0);
        lv_obj_set_style_text_font(l2, &lv_font_montserrat_12, 0);

        lv_obj_add_event_cb(btn, on_tinyml_click, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    }

    if (s_tinyml_count <= 2) {
        lv_obj_t *hint = lv_label_create(s_scr_tinyml_list);
        lv_obj_set_width(hint, 224);
        lv_label_set_text(hint, "Copy .espdl / .tflite / .mud\ninto /sdcard/models/");
        lv_obj_set_style_text_color(hint, lv_color_hex(0x94A3B8), 0);
        lv_obj_set_style_text_font(hint, &lv_font_montserrat_12, 0);
    }

    lv_obj_t *back = lv_button_create(s_scr_tinyml_list);
    lv_obj_set_width(back, 224);
    style_btn(back, 0x3D2645);
    lv_obj_t *bl = lv_label_create(back);
    lv_label_set_text(bl, "< Back to Launcher");
    lv_obj_set_style_text_color(bl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(back, on_tinyml_click, LV_EVENT_CLICKED, (void *)(intptr_t)-1);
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
    maix_radar_set_app_active(target == MAIX_APP_RADAR);
    maix_sonic_set_app_active(target == MAIX_APP_SONIC);

    if (target == MAIX_APP_LAUNCHER) {
        lv_group_set_editing(s_grp, false);
        lv_screen_load(s_scr_launcher);
        clear_and_repopulate_group((lv_obj_t *)lv_obj_get_user_data(s_scr_launcher));
    } else if (target == MAIX_APP_PY_APPS) {
        lv_group_set_editing(s_grp, false);
        populate_py_list_screen();
        lv_screen_load(s_scr_py_list);
        clear_and_repopulate_group(s_scr_py_list);
    } else if (target == MAIX_APP_TINYML_LIST) {
        lv_group_set_editing(s_grp, false);
        populate_tinyml_list_screen();
        lv_screen_load(s_scr_tinyml_list);
        clear_and_repopulate_group(s_scr_tinyml_list);
    } else if (target == MAIX_APP_BLE) {
        lv_group_set_editing(s_grp, false);
        populate_ble_screen();
        lv_screen_load(s_scr_ble);
        clear_and_repopulate_group(s_scr_ble);
    } else if (target == MAIX_APP_NETWORK) {
        lv_group_set_editing(s_grp, false);
        refresh_network_screen_ui();
        lv_screen_load(s_scr_network);
        clear_and_repopulate_group(s_scr_network);
    } else if (target == MAIX_APP_WEB_INFO) {
        lv_group_set_editing(s_grp, false);
        lv_screen_load(s_scr_info);
        clear_and_repopulate_group(s_scr_info);
    } else {
        if (target == MAIX_APP_FILTERS) {
            maix_filter_edit_begin();
            s_flt_state = FLT_UI_SELECT_FILTER;
            s_flt_param_idx = 0;
            s_flt_param_dirty = false;
            s_flt_save_cursor = 0;
            maix_filter_id_t first = maix_filter_first_active();
            if (first != MAIX_FLT_NONE) s_flt_cursor = (int)first;
            else if (s_flt_cursor < 1 || s_flt_cursor >= MAIX_FLT_COUNT) s_flt_cursor = (int)MAIX_FLT_XOR_CONTRAST;
        }
        lv_screen_load(s_scr_live);
        lv_group_remove_all_objs(s_grp);
        lv_group_add_obj(s_grp, s_btn_live_act);
        lv_group_focus_obj(s_btn_live_act);
        /* Enter LVGL encoder edit mode so top wheel & side buttons fire LV_EVENT_KEY directly */
        lv_group_set_editing(s_grp, true);
        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s | BTN1=Back", maix_ui_app_name(target));
        lv_label_set_text(s_lbl_live_hud, s_live_hud_txt);
    }
}

static void ui_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_ui_switch_req) {
        s_ui_switch_req = false;
        s_enc_click_cnt = 0;
        s_enc_pressing = false;
        s_enc_long_fired = false;
        apply_screen_switch_locked(s_ui_switch_target);
    }

    /* Check >0.3s top-wheel hold in Camera & Rec (guaranteed 33ms tick resolution) */
    if (s_cur_app == MAIX_APP_CAMERA) {
        if (s_enc_pressing && !s_enc_long_fired &&
            (esp_timer_get_time() - s_enc_press_start_us) >= 300000LL) {
            s_enc_long_fired = true;
            s_enc_click_cnt = 0;
            trigger_camera_long_press_record();
        }
        if (s_grp && !lv_group_get_editing(s_grp)) {
            lv_group_set_editing(s_grp, true);
        }
    }

    /* Resolve single vs double short press on top rotary wheel in Camera & Rec (280ms multi-click window) */
    if (s_cur_app == MAIX_APP_CAMERA && s_enc_click_cnt > 0 && !s_enc_pressing &&
        (esp_timer_get_time() - s_enc_last_click_us) >= 280000LL) {
        int cnt = s_enc_click_cnt;
        s_enc_click_cnt = 0;
        if (cnt == 1) {
            if (!s_cam_photo_req) {
                maix_cam_status_t cst;
                maix_cam_get_status(&cst);
                uint16_t pw = (cst.sensor_w >= 16) ? (uint16_t)(cst.sensor_w & ~15u) : MAIX_CAM_W;
                uint16_t ph = (cst.sensor_h >= 8)  ? (uint16_t)(cst.sensor_h & ~7u)  : MAIX_CAM_H;
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Saving %ux%u...", (unsigned)pw, (unsigned)ph);
                s_cam_toast_until_us = esp_timer_get_time() + 12000000LL;
                s_cam_photo_req = true;
            }
        } else if (cnt == 2) {
            s_cam_wheel_mode = (cam_wheel_mode_t)(((int)s_cam_wheel_mode + 1) % CAM_WHEEL_COUNT);
            char eb[16], ib[16];
            maix_cam_format_exposure(maix_cam_get_exposure_us(), eb, sizeof(eb));
            maix_cam_format_iso(maix_cam_get_iso(), maix_cam_is_iso_manual(), ib, sizeof(ib));
            if (s_cam_wheel_mode == CAM_WHEEL_EXP) {
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Wheel: Exposure (%s)", eb);
            } else if (s_cam_wheel_mode == CAM_WHEEL_ISO) {
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Wheel: ISO (%s)", ib);
            } else {
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Wheel: Zoom (%.2fx)", maix_cam_get_zoom());
            }
            s_cam_toast_until_us = esp_timer_get_time() + 1400000LL;
        }
    }

    /* Resolve single tap on top rotary wheel in CV Filters (300ms window; double-tap fires immediately) */
    if (s_cur_app == MAIX_APP_FILTERS && s_enc_click_cnt == 1 &&
        (esp_timer_get_time() - s_enc_last_click_us) >= 300000LL) {
        s_enc_click_cnt = 0;
        handle_filter_single_tap();
    }

    if (s_was_exp_eval && !maix_cam_is_exposure_evaluating()) {
        s_was_exp_eval = false;
        char eb[16];
        maix_cam_format_exposure(maix_cam_get_exposure_us(), eb, sizeof(eb));
        snprintf(s_cam_toast, sizeof(s_cam_toast), "Opt Exp: %s (MAN)", eb);
        s_cam_toast_until_us = esp_timer_get_time() + 1600000LL;
    }
    if (s_was_iso_eval && !maix_cam_is_iso_evaluating()) {
        s_was_iso_eval = false;
        snprintf(s_cam_toast, sizeof(s_cam_toast), "Opt ISO: %u (MAN)",
                 (unsigned)maix_cam_get_iso());
        s_cam_toast_until_us = esp_timer_get_time() + 1600000LL;
    }

    if (s_cur_app == MAIX_APP_LAUNCHER && s_lbl_status_top) {
        maix_wifi_status_t wst;
        maix_wifi_get_status(&wst);
        int bp = maix_hw_battery_pct();
        char buf[64];
        snprintf(buf, sizeof(buf), "MaixOS | %s | %d%%",
                 maix_usb_is_lan_up() ? MAIX_USB_LAN_IP :
                 (wst.sta_connected ? wst.sta_ip : (wst.ap_active ? "192.168.4.1" : "Net OFF")),
                 bp >= 0 ? bp : 100);
        lv_label_set_text(s_lbl_status_top, buf);
        update_network_btn_ui();
    } else if (s_cur_app == MAIX_APP_NETWORK) {
        refresh_network_screen_ui();
    } else if (s_cur_app == MAIX_APP_BLE && s_lbl_ble_status) {
        maix_ble_status_t bst;
        maix_ble_get_status(&bst);
        uint32_t sig = ((uint32_t)bst.connected << 24) | ((uint32_t)bst.scanning << 23) |
                       ((uint32_t)bst.has_vcs << 22) | (uint32_t)(bst.scan_count & 0xFFFF);
        if (sig != s_ble_ui_sig) {
            populate_ble_screen();
            lv_screen_load(s_scr_ble);
            clear_and_repopulate_group(s_scr_ble);
        } else {
            char sbuf[180];
            if (bst.connected) {
                snprintf(sbuf, sizeof(sbuf),
                         "%s (%ddBm)\nBat:%d%% Vol:%s%d%s\nSvc:%d %s%s%s",
                         bst.peer_name[0] ? bst.peer_name : bst.peer_addr,
                         (int)bst.peer_rssi,
                         bst.battery_pct >= 0 ? bst.battery_pct : 0,
                         bst.vcs_mute ? "MUTE/" : "",
                         bst.vcs_volume >= 0 ? (bst.vcs_volume * 100 / 255) : -1,
                         bst.vcs_volume >= 0 ? "%" : "",
                         bst.service_count,
                         (bst.has_pacs || bst.has_ascs) ? "[LEA] " : "",
                         bst.has_vcs ? "[VCS] " : "",
                         bst.bonded ? "[BOND]" : "");
            } else {
                snprintf(sbuf, sizeof(sbuf), "%s\nMAC: %s\n(C6 BLE 5.3 only)",
                         bst.status, bst.own_addr[0] ? bst.own_addr : "--");
            }
            lv_label_set_text(s_lbl_ble_status, sbuf);
        }
    } else if (s_cur_app == MAIX_APP_WEB_INFO && s_lbl_info_body) {
        maix_wifi_status_t wst;
        maix_wifi_get_status(&wst);
        maix_cam_status_t cst;
        maix_cam_get_status(&cst);
        maix_usb_status_t ust;
        maix_usb_get_status(&ust);
        char buf[300];
        snprintf(buf, sizeof(buf),
                 "Web IDE: http://%s\n"
                 "USB LAN: http://%s (%s)\n"
                 "SoftAP : %s (maixcam2)\n"
                 "MJPEG  : :81/stream  Comm: :5555\n"
                 "Camera : %s (%.1f fps)\n"
                 "PSRAM  : %lu KB  Bat: %dmV\n"
                 "Drives : %s  LED: %d%%  BL: %d%%",
                 maix_wifi_best_ip(),
                 ust.lan_ip, ust.lan_enabled ? (ust.usb_attached ? "UP" : "Ready") : "OFF",
                 wst.ap_ssid[0] ? wst.ap_ssid : "MaixP4-EYE",
                 cst.status, cst.fps,
                 (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
                 maix_hw_battery_mv(),
                 ust.drive_exposed ? "USB Ext" : (maix_hw_sd_mounted() ? "SD+P4" : "P4/SPIFFS"),
                 maix_hw_get_led_pct(),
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
    if (s_cur_app == MAIX_APP_TINYML_LIVE) {
        maix_ui_set_app(MAIX_APP_TINYML_LIST);
        return;
    }
    if (s_cur_app == MAIX_APP_BLE) {
        maix_ble_scan_stop();
        maix_ui_set_app(MAIX_APP_NETWORK);
        return;
    }
    if (s_cur_app == MAIX_APP_CAMERA && maix_cam_is_recording()) {
        maix_cam_record_toggle(NULL, 0);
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
        if (app == MAIX_APP_LAUNCHER || app == MAIX_APP_PY_APPS || app == MAIX_APP_TINYML_LIST ||
            app == MAIX_APP_BLE || app == MAIX_APP_NETWORK || app == MAIX_APP_WEB_INFO) {
            /* Stream smoothly (~20fps) when WLAN Hotspot or USB LAN is active */
            if (maix_cam_read_rgb565(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 100)) {
                maix_filter_apply_active_pipeline(s_work_320, MAIX_CAM_W, MAIX_CAM_H);
                maix_cam_publish_display_frame(s_work_320, MAIX_CAM_W, MAIX_CAM_H);
            }
            vTaskDelay(pdMS_TO_TICKS((maix_wifi_is_ap_enabled() || maix_usb_is_lan_up()) ? 35 : 180));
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

        /* Handle async full-res photo snap (with full-res filter recalculation) without blocking LVGL */
        if (s_cam_photo_req) {
            s_cam_photo_req = false;
            char path[96] = {0};
            if (maix_cam_capture_photo(path, sizeof(path)) == ESP_OK) {
                maix_cam_status_t cst;
                maix_cam_get_status(&cst);
                uint16_t pw = (cst.sensor_w >= 16) ? (uint16_t)(cst.sensor_w & ~15u) : MAIX_CAM_W;
                uint16_t ph = (cst.sensor_h >= 8)  ? (uint16_t)(cst.sensor_h & ~7u)  : MAIX_CAM_H;
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Saved %ux%u JPG!", (unsigned)pw, (unsigned)ph);
            } else {
                snprintf(s_cam_toast, sizeof(s_cam_toast), "Snap failed");
            }
            s_cam_toast_until_us = esp_timer_get_time() + 1800000LL;
        }

        /* Grab live 320x240 camera frame */
        maix_cam_read_rgb565(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 100);

        /* Apply saved global filter pipeline for ALL modules (Camera & Rec, AI, Blobs, QR, Line, 3D) */
        if (app != MAIX_APP_FILTERS) {
            maix_filter_apply_active_pipeline(s_work_320, MAIX_CAM_W, MAIX_CAM_H);
        }

        int64_t now = esp_timer_get_time();
        if (now > t_last) {
            float inst = 1000000.0f / (float)(now - t_last);
            app_fps = app_fps * 0.75f + inst * 0.25f;
        }
        t_last = now;

        if (app == MAIX_APP_CAMERA) {
            if (maix_cam_is_saving_movie()) {
                char stage[32] = {0};
                uint8_t pct = maix_cam_get_save_progress(stage, sizeof(stage));
                maix_cam_status_t cst;
                maix_cam_get_status(&cst);

                /* Centered Saving Movie progress bar card inside visible 240x240 LCD crop (x=40..280) */
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, 76, 216, 86, MAIX_RGB565(10, 16, 30));
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, 76, 216, 86, MAIX_COL_CYAN, 2);
                char hdr[36];
                snprintf(hdr, sizeof(hdr), "SAVING MOVIE %ux%u", (unsigned)cst.rec_w, (unsigned)cst.rec_h);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 62, 86, hdr, MAIX_COL_CYAN, 1);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 62, 102,
                                 stage[0] ? stage : "Finalizing...", MAIX_COL_WHITE, 1);

                /* Progress bar track + fill */
                int bx = 62, by = 118, bw = 196, bh = 16;
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, bx, by, bw, bh, MAIX_RGB565(28, 36, 54));
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, bx, by, bw, bh, MAIX_COL_WHITE, 1);
                int fill_w = ((bw - 4) * (int)(pct > 100 ? 100 : pct)) / 100;
                if (fill_w > 0) {
                    maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, bx + 2, by + 2, fill_w, bh - 4,
                                          pct >= 100 ? MAIX_COL_GREEN : MAIX_COL_CYAN);
                }
                char ptxt[32];
                snprintf(ptxt, sizeof(ptxt), "%u%% (%lu frames)", (unsigned)pct, (unsigned long)cst.rec_frames);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 62, 142, ptxt, MAIX_COL_YELLOW, 1);
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Saving movie... %u%%", (unsigned)pct);
            } else {
                if (maix_cam_is_recording()) {
                    maix_cam_status_t cst;
                    maix_cam_get_status(&cst);
                    int sec = (int)((esp_timer_get_time() - s_rec_ui_start_us) / 1000000LL);
                    if (sec < 0) sec = 0;
                    maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 46, 6, 176, 18, MAIX_RGB565(18, 8, 12));
                    maix_draw_circle(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 56, 15, 5,
                                     ((sec & 1) == 0) ? MAIX_COL_RED : MAIX_COL_ORANGE, -1);
                    char rtxt[32];
                    snprintf(rtxt, sizeof(rtxt), "REC %ux%u %02d:%02d",
                             (unsigned)cst.rec_w, (unsigned)cst.rec_h, sec / 60, sec % 60);
                    maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 66, 11, rtxt, MAIX_COL_RED, 1);
                }
                if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
                } else {
                    int lpct = maix_hw_get_led_pct();
                    float z = maix_cam_get_zoom();
                    char zbuf[12], ebuf[16], ibuf[12], fbuf[12];
                    snprintf(zbuf, sizeof(zbuf), z >= 10.0f ? "%.1fx" : "%.2fx", z);
                    if (maix_cam_is_exposure_evaluating()) {
                        snprintf(ebuf, sizeof(ebuf), "EVAL");
                    } else {
                        maix_cam_format_exposure(maix_cam_get_exposure_us(), ebuf, sizeof(ebuf));
                    }
                    if (maix_cam_is_iso_evaluating()) {
                        snprintf(ibuf, sizeof(ibuf), "I:EV");
                    } else if (maix_cam_is_iso_manual()) {
                        snprintf(ibuf, sizeof(ibuf), "I:%u", (unsigned)maix_cam_get_iso());
                    } else {
                        snprintf(ibuf, sizeof(ibuf), "I:A");
                    }
                    int fcnt = maix_filter_active_count();
                    if (fcnt == 1) {
                        snprintf(fbuf, sizeof(fbuf), "%s ", maix_filter_short_name(maix_filter_first_active()));
                    } else if (fcnt > 1) {
                        snprintf(fbuf, sizeof(fbuf), "F:%d ", fcnt);
                    } else {
                        fbuf[0] = '\0';
                    }
                    if (s_cam_wheel_mode == CAM_WHEEL_EXP) {
                        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                                 "%s [%s] %s %sL:%d%%",
                                 zbuf, ebuf, ibuf, fbuf, lpct);
                    } else if (s_cam_wheel_mode == CAM_WHEEL_ISO) {
                        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                                 "%s %s [%s] %sL:%d%%",
                                 zbuf, ebuf, ibuf, fbuf, lpct);
                    } else {
                        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                                 "[%s] %s %s %sL:%d%%",
                                 zbuf, ebuf, ibuf, fbuf, lpct);
                    }
                }
            }
        } else if (app == MAIX_APP_FILTERS) {
            maix_filter_pipeline_t *ep = maix_filter_edit_get();
            maix_filter_id_t fid = (maix_filter_id_t)s_flt_cursor;
            flt_ui_state_t st = s_flt_state;
            int pcnt = maix_filter_param_count(fid);
            int on_cnt = maix_filter_edit_enabled_count();

            /* Run working pipeline; in Filter Selection also preview highlighted filter if currently OFF */
            maix_filter_pipeline_apply(ep, s_work_320, MAIX_CAM_W, MAIX_CAM_H);
            if (st == FLT_UI_SELECT_FILTER && !ep->cfg[fid].enabled) {
                maix_filter_apply_one_cfg(fid, &ep->cfg[fid], s_work_320, MAIX_CAM_W, MAIX_CAM_H);
            }

            /* Draw clean interactive overlay inside visible 240x240 LCD crop (x=40..280) */
            const uint16_t bg_card = MAIX_RGB565(10, 16, 30);
            const uint16_t bg_hi   = MAIX_RGB565(18, 72, 92);
            if (st == FLT_UI_SELECT_FILTER) {
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 42, 212, 236, 24, bg_card);
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 42, 212, 236, 24,
                               ep->cfg[fid].enabled ? MAIX_COL_GREEN : MAIX_COL_CYAN, 1);
                char bar[42];
                snprintf(bar, sizeof(bar), "P:%d | 1x:Cfg/ON 2x:Save/Rst", on_cnt);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 48, 220, bar, MAIX_COL_WHITE, 1);
            } else if (st == FLT_UI_SELECT_PARAM) {
                int total_rows = pcnt + 1;
                int box_h = 26 + total_rows * 14;
                int y0 = 236 - box_h;
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 42, y0, 236, box_h, bg_card);
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 42, y0, 236, box_h, MAIX_COL_CYAN, 1);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 48, y0 + 5,
                                 "PARAMS (1x:Edit 2x:Filters)", MAIX_COL_CYAN, 1);
                for (int r = 0; r < total_rows; r++) {
                    int ry = y0 + 18 + r * 14;
                    bool sel = (r == s_flt_param_idx);
                    if (sel) {
                        maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 45, ry - 2, 230, 13, bg_hi);
                    }
                    char line[40];
                    if (r < pcnt) {
                        const maix_filter_param_desc_t *d = maix_filter_param_desc(fid, r);
                        char vb[16];
                        maix_filter_format_param(fid, r, ep->cfg[fid].params[r], vb, sizeof(vb));
                        snprintf(line, sizeof(line), "%c %-10s : %s", sel ? '>' : ' ', d ? d->name : "Param", vb);
                    } else {
                        snprintf(line, sizeof(line), "%c Active     : %s", sel ? '>' : ' ',
                                 ep->cfg[fid].enabled ? "ON" : "OFF");
                    }
                    maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 48, ry + 1, line,
                                     sel ? MAIX_COL_YELLOW : MAIX_COL_WHITE, 1);
                }
            } else if (st == FLT_UI_EDIT_PARAM) {
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 42, 166, 236, 70, bg_card);
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 42, 166, 236, 70,
                               s_flt_param_dirty ? MAIX_COL_YELLOW : MAIX_COL_GREEN, 1);
                char hdr[40], vb[16];
                float ratio = 0.0f;
                if (s_flt_param_idx >= pcnt) {
                    snprintf(vb, sizeof(vb), "%s", ep->cfg[fid].enabled ? "ON" : "OFF");
                    snprintf(hdr, sizeof(hdr), "Active: %s%s", vb, s_flt_param_dirty ? "*" : "");
                    ratio = ep->cfg[fid].enabled ? 1.0f : 0.0f;
                } else {
                    const maix_filter_param_desc_t *d = maix_filter_param_desc(fid, s_flt_param_idx);
                    float v = ep->cfg[fid].params[s_flt_param_idx];
                    maix_filter_format_param(fid, s_flt_param_idx, v, vb, sizeof(vb));
                    snprintf(hdr, sizeof(hdr), "%s: %s%s", d ? d->name : "Val", vb, s_flt_param_dirty ? "*" : "");
                    if (d && d->max_val > d->min_val) {
                        ratio = (v - d->min_val) / (d->max_val - d->min_val);
                    }
                }
                if (ratio < 0.0f) ratio = 0.0f;
                if (ratio > 1.0f) ratio = 1.0f;
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 50, 174, hdr,
                                 s_flt_param_dirty ? MAIX_COL_YELLOW : MAIX_COL_GREEN, 1);
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 50, 192, 220, 14, MAIX_COL_WHITE, 1);
                int fw = (int)(ratio * 216.0f + 0.5f);
                if (fw > 0) {
                    maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, 194, fw, 10,
                                          s_flt_param_dirty ? MAIX_COL_ORANGE : MAIX_COL_GREEN);
                }
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 50, 218,
                                 "1x:Save Param   2x:Params", MAIX_COL_WHITE, 1);
            } else if (st == FLT_UI_SAVE_RESET) {
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 46, 70, 228, 110, bg_card);
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 46, 70, 228, 110, MAIX_COL_CYAN, 2);
                char ttl[40];
                snprintf(ttl, sizeof(ttl), "PIPELINE (%d ACTIVE)", on_cnt);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 56, 80, ttl, MAIX_COL_CYAN, 1);
                static const char *k_opts[3] = {
                    "SAVE & KEEP PIPELINE",
                    "RESET ALL FILTERS",
                    "CANCEL (KEEP EDITING)",
                };
                static const uint16_t k_ocol[3] = {MAIX_COL_GREEN, MAIX_COL_RED, MAIX_COL_YELLOW};
                for (int i = 0; i < 3; i++) {
                    int ry = 100 + i * 20;
                    bool sel = (i == s_flt_save_cursor);
                    if (sel) {
                        maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, ry - 3, 216, 16, bg_hi);
                    }
                    char row[36];
                    snprintf(row, sizeof(row), "%c %s", sel ? '>' : ' ', k_opts[i]);
                    maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 56, ry + 1, row,
                                     sel ? k_ocol[i] : MAIX_COL_WHITE, 1);
                }
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 56, 164,
                                 "Wheel:Pick  1x:Confirm", MAIX_COL_WHITE, 1);
            }

            if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
            } else if (st == FLT_UI_SELECT_FILTER) {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                         "%d/%d [%s] %s",
                         (int)fid, (int)MAIX_FLT_COUNT - 1,
                         ep->cfg[fid].enabled ? "ON" : "OFF",
                         maix_filter_name(fid));
            } else if (st == FLT_UI_SELECT_PARAM) {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                         "CFG: %s [%s]", maix_filter_name(fid),
                         ep->cfg[fid].enabled ? "ON" : "OFF");
            } else if (st == FLT_UI_EDIT_PARAM) {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                         "EDIT: %s (%.0ffps)", maix_filter_short_name(fid), app_fps);
            } else {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                         "PIPELINE: %d ON | 1x=OK", on_cnt);
            }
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
        } else if (app == MAIX_APP_TINYML_LIVE) {
            if (s_tinyml_load_req) {
                s_tinyml_load_req = false;
                char path_copy[128];
                snprintf(path_copy, sizeof(path_copy), "%s", s_tinyml_pending_path);
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 40, 95, 240, 48, MAIX_RGB565(12, 20, 38));
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 40, 95, 240, 48, MAIX_COL_CYAN, 2);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, 112, "Loading TinyML...", MAIX_COL_CYAN, 2);
                maix_cv_crop_to_240(s_work_320, s_lcd_240);
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Loading model...");
                s_frame_dirty = true;
                vTaskDelay(pdMS_TO_TICKS(15));
                maix_tinyml_load(path_copy, MAIX_TINYML_TASK_AUTO);
            }

            maix_tinyml_status_t st;
            maix_tinyml_get_status(&st);
            if (!st.loaded) {
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 44, 88, 232, 60, MAIX_RGB565(48, 12, 16));
                maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 44, 88, 232, 60, MAIX_COL_RED, 2);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, 98, "TINYML LOAD ERR", MAIX_COL_RED, 1);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 52, 116, st.error[0] ? st.error : "Select a model", MAIX_COL_WHITE, 1);
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "Load failed | BTN1=Models");
            } else if (st.task == MAIX_TINYML_TASK_CLASSIFY) {
                maix_cls_result_t cls[3];
                float ms = 0.0f;
                int nc = maix_tinyml_classify(s_work_320, MAIX_CAM_W, MAIX_CAM_H, cls, 3, &ms);
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 40, 4, 240, 14 + nc * 14, MAIX_RGB565(10, 16, 30));
                for (int i = 0; i < nc; i++) {
                    char line[48];
                    snprintf(line, sizeof(line), "%d:%s %.0f%%", i + 1, cls[i].label, cls[i].score * 100.0f);
                    maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 46, 8 + i * 14, line,
                                     i == 0 ? MAIX_COL_GREEN : MAIX_COL_WHITE, 1);
                }
                if (nc > 0) {
                    char msg[96];
                    snprintf(msg, sizeof(msg), "CLS:%s,%.3f", cls[0].label, cls[0].score);
                    maix_comm_report_text(0x16, msg);
                }
                if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
                } else {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s %.0f%% %.0fms",
                             nc > 0 ? cls[0].label : "none", nc > 0 ? cls[0].score * 100.0f : 0.0f, ms);
                }
            } else if (st.task == MAIX_TINYML_TASK_DETECT) {
                maix_ai_det_t dets[10];
                float ms = 0.0f;
                int n = maix_tinyml_detect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, s_tinyml_conf_th, 0.45f, dets, 10, &ms);
                static const uint16_t k_det_cols[6] = {
                    MAIX_COL_GREEN, MAIX_COL_CYAN, MAIX_COL_YELLOW,
                    MAIX_COL_MAGENTA, MAIX_COL_ORANGE, MAIX_COL_RED
                };
                static const uint8_t k_pose_limbs[16][2] = {
                    {0,1},{0,2},{1,3},{2,4},{5,6},{5,7},{7,9},{6,8},
                    {8,10},{5,11},{6,12},{11,12},{11,13},{13,15},{12,14},{14,16}
                };
                for (int i = 0; i < n; i++) {
                    uint16_t bcol = k_det_cols[(unsigned)dets[i].class_id % 6];
                    maix_draw_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, dets[i].x, dets[i].y, dets[i].w, dets[i].h, bcol, 2);
                    char tag[40];
                    snprintf(tag, sizeof(tag), "%s %.2f", dets[i].label, dets[i].score);
                    maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, dets[i].x, dets[i].y > 10 ? dets[i].y - 10 : 0, tag, bcol, 1);
                    if (dets[i].num_keypoints >= 17) {
                        for (int l = 0; l < 16; l++) {
                            int a = k_pose_limbs[l][0], b = k_pose_limbs[l][1];
                            int ax = dets[i].keypoints[a * 2], ay = dets[i].keypoints[a * 2 + 1];
                            int bx = dets[i].keypoints[b * 2], by = dets[i].keypoints[b * 2 + 1];
                            if ((ax > 0 || ay > 0) && (bx > 0 || by > 0)) {
                                maix_draw_line(s_work_320, MAIX_CAM_W, MAIX_CAM_H, ax, ay, bx, by, MAIX_COL_CYAN, 2);
                            }
                        }
                    }
                    for (int k = 0; k < dets[i].num_keypoints; k++) {
                        int kx = dets[i].keypoints[k * 2], ky = dets[i].keypoints[k * 2 + 1];
                        if (kx > 0 || ky > 0) {
                            maix_draw_circle(s_work_320, MAIX_CAM_W, MAIX_CAM_H, kx, ky, 2, MAIX_COL_YELLOW, -1);
                        }
                    }
                }
                if (n > 0) {
                    char msg[96];
                    snprintf(msg, sizeof(msg), "DET:%s,%d,%d,%d,%d,%.2f",
                             dets[0].label, dets[0].x, dets[0].y, dets[0].w, dets[0].h, dets[0].score);
                    maix_comm_report_text(0x17, msg);
                }
                if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
                } else {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "[%s] D:%d %.0fms %.1ffps",
                             maix_tinyml_backend_name(st.backend), n, ms, app_fps);
                }
            } else {
                float raw[8] = {0};
                float ms = 0.0f;
                int nr = maix_tinyml_infer_raw(NULL, 0, s_work_320, MAIX_CAM_W, MAIX_CAM_H, 0, raw, 8, &ms);
                maix_draw_filled_rect(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 40, 4, 240, 46, MAIX_RGB565(10, 16, 30));
                char r1[56], r2[56];
                snprintf(r1, sizeof(r1), "RAW[%s] out=%d (%.0fms)", maix_tinyml_backend_name(st.backend), st.output.numel, ms);
                snprintf(r2, sizeof(r2), "v: %.2f %.2f %.2f %.2f",
                         nr > 0 ? raw[0] : 0.0f, nr > 1 ? raw[1] : 0.0f,
                         nr > 2 ? raw[2] : 0.0f, nr > 3 ? raw[3] : 0.0f);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 46, 10, r1, MAIX_COL_CYAN, 1);
                maix_draw_string(s_work_320, MAIX_CAM_W, MAIX_CAM_H, 46, 28, r2, MAIX_COL_YELLOW, 1);
                if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
                } else {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "RAW %.0fms | ENC=Task", ms);
                }
            }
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
        } else if (app == MAIX_APP_VEC3D) {
            maix_vec3d_process_and_render(s_work_320);
            if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
            } else {
                maix_vec3d_status_t vst;
                maix_vec3d_get_status(&vst);
                if (vst.mode == MAIX_VEC3D_MODE_VIEW) {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                             "3D N:%d E:%d | ENC=Scan B1=Save", vst.node_count, vst.edge_count);
                } else {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                             "N:%d E:%d 3D:%.0f%% | ENC=View", vst.node_count, vst.edge_count, vst.depth_ready_pct);
                }
            }
        } else if (app == MAIX_APP_RADAR) {
            maix_radar_view_t rv = (maix_radar_view_t)(s_sub_mode % MAIX_RADAR_VIEW_COUNT);
            maix_radar_render_frame(s_work_320, rv);
            if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
            } else {
                maix_radar_state_t rst;
                maix_radar_get_state(&rst);
                if (rst.sample.fall || rst.fall_latched) {
                    if (rst.sample.has_range_vel) {
                        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                                 "FALL ALARM! %ldcm | B1=Clear", (long)rst.sample.dist_cm);
                    } else {
                        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                                 "FALL ALARM! %.1flx | B1=Clear", (double)rst.sample.lux_f);
                    }
                } else if (rst.streaming) {
                    if (rst.sample.has_range_vel) {
                        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                                 "%s %ldcm %+ldcm/s | ENC=View",
                                 rst.sample.presence ? "HUMAN" : "CLEAR",
                                 (long)rst.sample.dist_cm, (long)rst.sample.vel_cms);
                    } else {
                        snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                                 "%s  %.1flx | ENC=View",
                                 rst.sample.presence ? "HUMAN" : "CLEAR",
                                 (double)rst.sample.lux_f);
                    }
                } else {
                    snprintf(s_live_hud_txt, sizeof(s_live_hud_txt),
                             rst.wifi_enabled ? "MR60FDA2 WiFi-API | ENC=View"
                                              : "MR60FDA2 USB-OTG | ENC=View");
                }
            }
        } else if (app == MAIX_APP_SONIC) {
            maix_sonic_render_frame(s_work_320, s_live_hud_txt, sizeof(s_live_hud_txt));
            if (s_cam_toast[0] && esp_timer_get_time() < s_cam_toast_until_us) {
                snprintf(s_live_hud_txt, sizeof(s_live_hud_txt), "%s", s_cam_toast);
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

void maix_ui_launch_tinyml(const char *model_path)
{
    if (!model_path || !model_path[0]) {
        maix_ui_set_app(MAIX_APP_TINYML_LIST);
        return;
    }
    snprintf(s_tinyml_pending_path, sizeof(s_tinyml_pending_path), "%s", model_path);
    s_tinyml_load_req = true;
    maix_ui_set_app(MAIX_APP_TINYML_LIVE);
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
        build_network_screen();
        build_live_screen();
        build_info_screen();

        apply_screen_switch_locked(MAIX_APP_LAUNCHER);
        lv_timer_create(ui_timer_cb, 33, NULL);
        bsp_display_unlock();
    }

    maix_py_set_frame_cb(maix_ui_push_py_frame);
    maix_hw_register_back_btn_cb(back_btn_handler);
    xTaskCreatePinnedToCore(vision_worker_task, "maix_vis", 16384, NULL, 5, NULL, 1);
    ESP_LOGI(TAG, "MaixOS 240x240 LVGL launcher started");
}

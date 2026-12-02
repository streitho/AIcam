#include "maix_py.h"
#include "maix_ai.h"
#include "maix_ble.h"
#include "maix_camera.h"
#include "maix_comm.h"
#include "maix_cv.h"
#include "maix_hw.h"
#include "maix_wifi.h"
#include "pocketpy.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "maix_py";

#define CONSOLE_CAP (16 * 1024)

static SemaphoreHandle_t s_con_lock = NULL;
static char *s_console = NULL;
static size_t s_console_len = 0;

static uint16_t *s_py_fb = NULL; /* 320x240 RGB565 working frame in PSRAM */
static maix_py_frame_cb_t s_frame_cb = NULL;

static volatile bool s_running = false;
static volatile bool s_exit_req = false;
static char s_run_name[64] = {0};
static char *s_pending_code = NULL;
static TaskHandle_t s_py_task = NULL;

static int64_t s_fps_last_us = 0;
static float s_fps_val = 0.0f;

static void console_append(const char *txt)
{
    if (!txt || !s_console || !s_con_lock) return;
    size_t n = strlen(txt);
    if (n == 0) return;
    xSemaphoreTake(s_con_lock, portMAX_DELAY);
    if (s_console_len + n + 1 >= CONSOLE_CAP) {
        /* Drop oldest half */
        size_t keep = CONSOLE_CAP / 2;
        if (s_console_len > keep) {
            memmove(s_console, s_console + (s_console_len - keep), keep);
            s_console_len = keep;
        } else {
            s_console_len = 0;
        }
    }
    if (n >= CONSOLE_CAP - 1 - s_console_len) {
        n = CONSOLE_CAP - 1 - s_console_len;
    }
    memcpy(s_console + s_console_len, txt, n);
    s_console_len += n;
    s_console[s_console_len] = '\0';
    xSemaphoreGive(s_con_lock);
}

static void pk_print_cb(const char *txt)
{
    console_append(txt);
}

static void pk_flush_cb(void) {}

static char *pk_importfile_cb(const char *path, int *data_size)
{
    if (!path || !data_size) return NULL;
    *data_size = 0;
    const char *dirs[3] = {MAIX_SD_ROOT "/scripts", MAIX_SPIFFS_ROOT, MAIX_SD_ROOT};
    char full[192];
    for (int i = 0; i < 3; i++) {
        snprintf(full, sizeof(full), "%s/%s", dirs[i], path);
        FILE *f = fopen(full, "rb");
        if (!f) continue;
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz <= 0 || sz > 128 * 1024) {
            fclose(f);
            return NULL;
        }
        char *buf = (char *)py_malloc((size_t)sz + 1);
        if (!buf) {
            fclose(f);
            return NULL;
        }
        size_t rd = fread(buf, 1, (size_t)sz, f);
        fclose(f);
        buf[rd] = '\0';
        *data_size = (int)rd;
        return buf;
    }
    return NULL;
}

/* ============================================================================
 * Native C bindings (`_maix`)
 * ============================================================================ */
static bool fn_cam_read(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    bool ok = maix_cam_read_rgb565(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, 200);
    int64_t now = esp_timer_get_time();
    if (s_fps_last_us > 0 && now > s_fps_last_us) {
        float inst = 1000000.0f / (float)(now - s_fps_last_us);
        s_fps_val = s_fps_val * 0.7f + inst * 0.3f;
    }
    s_fps_last_us = now;
    py_newbool(py_retval(), ok);
    return true;
}

static bool fn_cam_flip(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(2);
    bool hf = py_tobool(py_arg(0));
    bool vf = py_tobool(py_arg(1));
    maix_cam_set_flip(hf, vf);
    py_newnone(py_retval());
    return true;
}

static bool fn_cam_zoom(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(1);
    py_f64 z = 1.0;
    if (!py_castfloat(py_arg(0), &z)) return false;
    maix_cam_set_zoom((float)z);
    py_newnone(py_retval());
    return true;
}

static bool fn_disp_show(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_cam_publish_display_frame(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    if (s_frame_cb) s_frame_cb(s_py_fb);
    vTaskDelay(pdMS_TO_TICKS(1));
    py_newnone(py_retval());
    return true;
}

static bool fn_draw_rect(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(6);
    int x = (int)py_toint(py_arg(0));
    int y = (int)py_toint(py_arg(1));
    int w = (int)py_toint(py_arg(2));
    int h = (int)py_toint(py_arg(3));
    uint16_t col = (uint16_t)py_toint(py_arg(4));
    int th = (int)py_toint(py_arg(5));
    maix_draw_rect(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, x, y, w, h, col, th);
    py_newnone(py_retval());
    return true;
}

static bool fn_draw_line(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(6);
    int x0 = (int)py_toint(py_arg(0));
    int y0 = (int)py_toint(py_arg(1));
    int x1 = (int)py_toint(py_arg(2));
    int y1 = (int)py_toint(py_arg(3));
    uint16_t col = (uint16_t)py_toint(py_arg(4));
    int th = (int)py_toint(py_arg(5));
    maix_draw_line(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, x0, y0, x1, y1, col, th);
    py_newnone(py_retval());
    return true;
}

static bool fn_draw_circle(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(5);
    int cx = (int)py_toint(py_arg(0));
    int cy = (int)py_toint(py_arg(1));
    int r = (int)py_toint(py_arg(2));
    uint16_t col = (uint16_t)py_toint(py_arg(3));
    int th = (int)py_toint(py_arg(4));
    maix_draw_circle(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, cx, cy, r, col, th);
    py_newnone(py_retval());
    return true;
}

static bool fn_draw_cross(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(4);
    int cx = (int)py_toint(py_arg(0));
    int cy = (int)py_toint(py_arg(1));
    uint16_t col = (uint16_t)py_toint(py_arg(2));
    int sz = (int)py_toint(py_arg(3));
    maix_draw_cross(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, cx, cy, col, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_draw_string(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(5);
    int x = (int)py_toint(py_arg(0));
    int y = (int)py_toint(py_arg(1));
    const char *s = py_tostr(py_arg(2));
    uint16_t col = (uint16_t)py_toint(py_arg(3));
    int scale = (int)py_toint(py_arg(4));
    maix_draw_string(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, x, y, s, col, scale);
    py_newnone(py_retval());
    return true;
}

static bool fn_find_blobs(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(3);
    py_Ref tlist = py_arg(0);
    int area_th = (int)py_toint(py_arg(1));
    int pix_th = (int)py_toint(py_arg(2));

    maix_lab_thresh_t th[8];
    int n_th = 0;
    if (py_islist(tlist)) {
        int len = py_list_len(tlist);
        for (int i = 0; i < len && n_th < 8; i++) {
            py_Ref item = py_list_getitem(tlist, i);
            if (py_islist(item) && py_list_len(item) >= 6) {
                th[n_th].l_min = (int8_t)py_toint(py_list_getitem(item, 0));
                th[n_th].l_max = (int8_t)py_toint(py_list_getitem(item, 1));
                th[n_th].a_min = (int8_t)py_toint(py_list_getitem(item, 2));
                th[n_th].a_max = (int8_t)py_toint(py_list_getitem(item, 3));
                th[n_th].b_min = (int8_t)py_toint(py_list_getitem(item, 4));
                th[n_th].b_max = (int8_t)py_toint(py_list_getitem(item, 5));
                n_th++;
            }
        }
    }
    maix_blob_t blobs[16];
    int nb = maix_cv_find_blobs(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, th, n_th, area_th, pix_th, blobs, 16);

    py_newlist(py_retval());
    for (int i = 0; i < nb; i++) {
        py_newlist(py_r0());
        int vals[8] = {blobs[i].x, blobs[i].y, blobs[i].w, blobs[i].h,
                       blobs[i].cx, blobs[i].cy, blobs[i].pixels, blobs[i].code};
        for (int k = 0; k < 8; k++) {
            py_newint(py_r1(), vals[k]);
            py_list_append(py_r0(), py_r1());
        }
        py_list_append(py_retval(), py_r0());
    }
    return true;
}

static bool fn_find_lines(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(1);
    int thr = (int)py_toint(py_arg(0));
    maix_line_t lines[8];
    int nl = maix_cv_find_lines(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, thr, lines, 8);
    py_newlist(py_retval());
    for (int i = 0; i < nl; i++) {
        py_newlist(py_r0());
        int vals[7] = {lines[i].x1, lines[i].y1, lines[i].x2, lines[i].y2,
                       lines[i].theta, lines[i].rho, lines[i].magnitude};
        for (int k = 0; k < 7; k++) {
            py_newint(py_r1(), vals[k]);
            py_list_append(py_r0(), py_r1());
        }
        py_list_append(py_retval(), py_r0());
    }
    return true;
}

static bool fn_find_edges(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(2);
    int thr = (int)py_toint(py_arg(0));
    bool ov = py_tobool(py_arg(1));
    maix_cv_find_edges(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, thr, ov);
    py_newnone(py_retval());
    return true;
}

static bool fn_find_qrcodes(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_qrcode_t qrs[4];
    int nq = maix_cv_find_qrcodes(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, qrs, 4);
    py_newlist(py_retval());
    for (int i = 0; i < nq; i++) {
        py_newlist(py_r0());
        py_newint(py_r1(), qrs[i].x); py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), qrs[i].y); py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), qrs[i].w); py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), qrs[i].h); py_list_append(py_r0(), py_r1());
        py_newstr(py_r1(), qrs[i].payload); py_list_append(py_r0(), py_r1());
        py_list_append(py_retval(), py_r0());
    }
    return true;
}

static bool fn_ai_detect(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(2);
    const char *spec = py_tostr(py_arg(0));
    py_f64 conf = 0.5;
    if (!py_castfloat(py_arg(1), &conf)) return false;

    maix_ai_model_t model = maix_ai_resolve_model(spec);
    maix_ai_det_t dets[12];
    float ms = 0.0f;
    int nd = maix_ai_detect(model, s_py_fb, MAIX_CAM_W, MAIX_CAM_H, (float)conf, dets, 12, &ms);

    py_newlist(py_retval());
    for (int i = 0; i < nd; i++) {
        py_newlist(py_r0());
        py_newint(py_r1(), dets[i].x);        py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), dets[i].y);        py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), dets[i].w);        py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), dets[i].h);        py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), dets[i].class_id); py_list_append(py_r0(), py_r1());
        py_newfloat(py_r1(), dets[i].score);  py_list_append(py_r0(), py_r1());
        py_newstr(py_r1(), dets[i].label);    py_list_append(py_r0(), py_r1());
        py_newlist(py_r1());
        for (int k = 0; k < dets[i].num_keypoints * 2; k++) {
            py_newint(py_r2(), dets[i].keypoints[k]);
            py_list_append(py_r1(), py_r2());
        }
        py_list_append(py_r0(), py_r1());
        py_list_append(py_retval(), py_r0());
    }
    return true;
}

static bool fn_img_save(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_cam_publish_display_frame(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    char p[96] = {0};
    bool ok = (maix_cam_capture_photo(p, sizeof(p)) == ESP_OK);
    py_newstr(py_retval(), ok ? p : "");
    return true;
}

static bool fn_comm_report(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(2);
    int cmd = (int)py_toint(py_arg(0));
    const char *txt = py_tostr(py_arg(1));
    maix_comm_report_text((uint8_t)cmd, txt);
    py_newnone(py_retval());
    return true;
}

static bool fn_need_exit(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newbool(py_retval(), s_exit_req);
    return true;
}

static bool fn_set_exit(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(1);
    s_exit_req = py_tobool(py_arg(0));
    py_newnone(py_retval());
    return true;
}

static bool fn_ticks_ms(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newint(py_retval(), (py_i64)(esp_timer_get_time() / 1000));
    return true;
}

static bool fn_sleep_ms(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(1);
    int ms = (int)py_toint(py_arg(0));
    if (ms < 0) ms = 0;
    if (ms > 5000) ms = 5000;
    vTaskDelay(pdMS_TO_TICKS(ms));
    py_newnone(py_retval());
    return true;
}

static bool fn_fps(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newfloat(py_retval(), s_fps_val);
    return true;
}

static bool fn_led(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(1);
    maix_hw_set_led(py_tobool(py_arg(0)));
    py_newnone(py_retval());
    return true;
}

static bool fn_mic_rms(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newfloat(py_retval(), maix_hw_mic_rms(NULL, 0));
    return true;
}

static bool fn_sys_ip(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newstr(py_retval(), maix_wifi_best_ip());
    return true;
}

static bool fn_sys_bat(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newint(py_retval(), maix_hw_battery_mv());
    return true;
}

static bool fn_sys_mem(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newint(py_retval(), (py_i64)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return true;
}

static bool fn_gpio_set(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(2);
    int pin = (int)py_toint(py_arg(0));
    int val = (int)py_toint(py_arg(1));
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)pin, val ? 1 : 0);
    py_newnone(py_retval());
    return true;
}

static bool fn_gpio_get(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(1);
    int pin = (int)py_toint(py_arg(0));
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
    py_newint(py_retval(), gpio_get_level((gpio_num_t)pin));
    return true;
}

static bool fn_ble_scan(int argc, py_StackRef argv)
{
    uint32_t ms = 8000;
    if (argc >= 1) ms = (uint32_t)py_toint(py_arg(0));
    py_newbool(py_retval(), maix_ble_scan_start(ms) == ESP_OK);
    return true;
}

static bool fn_ble_devices(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_ble_dev_t devs[MAIX_BLE_MAX_DEVS];
    int nd = maix_ble_get_devices(devs, MAIX_BLE_MAX_DEVS);
    py_newlist(py_retval());
    for (int i = 0; i < nd; i++) {
        py_newlist(py_r0());
        py_newstr(py_r1(), devs[i].name);          py_list_append(py_r0(), py_r1());
        py_newstr(py_r1(), devs[i].addr_str);      py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), devs[i].addr_type);     py_list_append(py_r0(), py_r1());
        py_newint(py_r1(), devs[i].rssi);          py_list_append(py_r0(), py_r1());
        py_newbool(py_r1(), devs[i].is_le_audio);  py_list_append(py_r0(), py_r1());
        py_list_append(py_retval(), py_r0());
    }
    return true;
}

static bool fn_ble_connect(int argc, py_StackRef argv)
{
    if (argc < 1) return ValueError("ble.connect(addr, addr_type=0)");
    const char *addr = py_tostr(py_arg(0));
    uint8_t atype = argc >= 2 ? (uint8_t)py_toint(py_arg(1)) : 0;
    py_newbool(py_retval(), maix_ble_connect(addr, atype) == ESP_OK);
    return true;
}

static bool fn_ble_disconnect(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    py_newbool(py_retval(), maix_ble_disconnect() == ESP_OK);
    return true;
}

static bool fn_ble_status(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_ble_status_t st;
    maix_ble_get_status(&st);
    py_newstr(py_retval(), st.status);
    return true;
}

static bool fn_ble_connected(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_ble_status_t st;
    maix_ble_get_status(&st);
    py_newbool(py_retval(), st.connected);
    return true;
}

static bool fn_ble_volume(int argc, py_StackRef argv)
{
    PY_CHECK_ARGC(1);
    int v = (int)py_toint(py_arg(0));
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    py_newbool(py_retval(), maix_ble_set_volume((uint8_t)v) == ESP_OK);
    return true;
}

/* MaixPy v4 Python compatibility shim loaded into `maix` module */
static const char *k_maix_bootstrap_py =
    "import _maix\n"
    "\n"
    "class _Color:\n"
    "    def __init__(self, r, g, b):\n"
    "        self.r, self.g, self.b = int(r), int(g), int(b)\n"
    "        self.rgb565 = ((self.r & 0xF8) << 8) | ((self.g & 0xFC) << 3) | ((self.b & 0xF8) >> 3)\n"
    "    @staticmethod\n"
    "    def from_rgb(r, g, b):\n"
    "        return _Color(r, g, b)\n"
    "\n"
    "def _col565(c):\n"
    "    if isinstance(c, int): return c\n"
    "    return getattr(c, 'rgb565', 0xFFFF)\n"
    "\n"
    "class _Image:\n"
    "    def width(self): return 320\n"
    "    def height(self): return 240\n"
    "    def draw_rect(self, x, y, w, h, color=0x07E0, thickness=2):\n"
    "        _maix.draw_rect(int(x), int(y), int(w), int(h), _col565(color), int(thickness))\n"
    "        return self\n"
    "    def draw_line(self, x1, y1, x2, y2, color=0x07E0, thickness=1):\n"
    "        _maix.draw_line(int(x1), int(y1), int(x2), int(y2), _col565(color), int(thickness))\n"
    "        return self\n"
    "    def draw_circle(self, x, y, r, color=0xFFE0, thickness=1):\n"
    "        _maix.draw_circle(int(x), int(y), int(r), _col565(color), int(thickness))\n"
    "        return self\n"
    "    def draw_cross(self, x, y, color=0xFFE0, size=5):\n"
    "        _maix.draw_cross(int(x), int(y), _col565(color), int(size))\n"
    "        return self\n"
    "    def draw_string(self, x, y, text, color=0xFFFF, scale=1):\n"
    "        _maix.draw_string(int(x), int(y), str(text), _col565(color), int(scale))\n"
    "        return self\n"
    "    def draw_keypoints(self, pts, color=0xFFE0, size=3):\n"
    "        c = _col565(color)\n"
    "        i = 0\n"
    "        while i + 1 < len(pts):\n"
    "            _maix.draw_circle(int(pts[i]), int(pts[i+1]), int(size), c, -1)\n"
    "            i += 2\n"
    "        return self\n"
    "    def find_blobs(self, thresholds, area_threshold=150, pixels_threshold=80):\n"
    "        return _maix.find_blobs(thresholds, int(area_threshold), int(pixels_threshold))\n"
    "    def find_lines(self, threshold=35):\n"
    "        return _maix.find_lines(int(threshold))\n"
    "    def find_edges(self, threshold=45, overlay=True):\n"
    "        _maix.find_edges(int(threshold), bool(overlay))\n"
    "        return self\n"
    "    def find_qrcodes(self):\n"
    "        return _maix.find_qrcodes()\n"
    "    def save(self, path=''):\n"
    "        return _maix.img_save(str(path))\n"
    "\n"
    "class _ImageMod:\n"
    "    Color = _Color\n"
    "    COLOR_RED = _Color(255, 48, 48)\n"
    "    COLOR_GREEN = _Color(40, 235, 90)\n"
    "    COLOR_BLUE = _Color(50, 145, 255)\n"
    "    COLOR_YELLOW = _Color(255, 225, 40)\n"
    "    COLOR_CYAN = _Color(40, 235, 245)\n"
    "    COLOR_WHITE = _Color(255, 255, 255)\n"
    "    COLOR_BLACK = _Color(0, 0, 0)\n"
    "\n"
    "class _Camera:\n"
    "    def __init__(self, width=320, height=240):\n"
    "        self._w, self._h = width, height\n"
    "        self._img = _Image()\n"
    "    def read(self):\n"
    "        _maix.cam_read()\n"
    "        return self._img\n"
    "    def hflip(self, en): _maix.cam_flip(bool(en), False)\n"
    "    def vflip(self, en): _maix.cam_flip(False, bool(en))\n"
    "    def zoom(self, z): _maix.cam_zoom(float(z))\n"
    "    def close(self): pass\n"
    "\n"
    "class _CameraMod:\n"
    "    Camera = _Camera\n"
    "\n"
    "class _Display:\n"
    "    def width(self): return 240\n"
    "    def height(self): return 240\n"
    "    def show(self, img=None): _maix.disp_show()\n"
    "\n"
    "class _DisplayMod:\n"
    "    Display = _Display\n"
    "\n"
    "class _DetObj:\n"
    "    def __init__(self, row):\n"
    "        self.x, self.y, self.w, self.h = row[0], row[1], row[2], row[3]\n"
    "        self.class_id, self.score, self.label, self.points = row[4], row[5], row[6], row[7]\n"
    "\n"
    "class _Detector:\n"
    "    def __init__(self, model='face'):\n"
    "        self.model = str(model)\n"
    "        self.labels = ['face'] if 'face' in self.model.lower() else ['person']\n"
    "    def detect(self, img=None, conf_th=0.5, iou_th=0.45):\n"
    "        rows = _maix.ai_detect(self.model, float(conf_th))\n"
    "        return [_DetObj(r) for r in rows]\n"
    "\n"
    "class _NNMod:\n"
    "    YOLO11 = _Detector\n"
    "    YOLOv8 = _Detector\n"
    "    Retinaface = _Detector\n"
    "    Detect = _Detector\n"
    "\n"
    "class _CommProto:\n"
    "    def report(self, cmd, body=''):\n"
    "        _maix.comm_report(int(cmd), str(body))\n"
    "\n"
    "class _CommMod:\n"
    "    CommProtocol = _CommProto\n"
    "\n"
    "class _AppMod:\n"
    "    def need_exit(self): return _maix.need_exit()\n"
    "    def set_exit_flag(self, v=True): _maix.set_exit(bool(v))\n"
    "\n"
    "class _TimeMod:\n"
    "    def ticks_ms(self): return _maix.ticks_ms()\n"
    "    def sleep_ms(self, ms): _maix.sleep_ms(int(ms))\n"
    "    def sleep(self, s): _maix.sleep_ms(int(s * 1000))\n"
    "    def fps(self): return _maix.fps()\n"
    "\n"
    "class _SysMod:\n"
    "    def device_name(self): return 'ESP32-P4-EYE (MaixOS)'\n"
    "    def ip_address(self): return _maix.sys_ip()\n"
    "    def battery_mv(self): return _maix.sys_bat()\n"
    "    def free_mem(self): return _maix.sys_mem()\n"
    "\n"
    "class _GpioMod:\n"
    "    def led(self, on): _maix.led(bool(on))\n"
    "    def write(self, pin, val): _maix.gpio_set(int(pin), int(val))\n"
    "    def read(self, pin): return _maix.gpio_get(int(pin))\n"
    "\n"
    "class _AudioMod:\n"
    "    def rms(self): return _maix.mic_rms()\n"
    "\n"
    "class _BleMod:\n"
    "    def scan(self, ms=8000): return _maix.ble_scan(int(ms))\n"
    "    def devices(self): return _maix.ble_devices()\n"
    "    def connect(self, addr, addr_type=0): return _maix.ble_connect(str(addr), int(addr_type))\n"
    "    def disconnect(self): return _maix.ble_disconnect()\n"
    "    def status(self): return _maix.ble_status()\n"
    "    def is_connected(self): return _maix.ble_connected()\n"
    "    def set_volume(self, vol): return _maix.ble_volume(int(vol))\n"
    "\n"
    "camera = _CameraMod()\n"
    "display = _DisplayMod()\n"
    "image = _ImageMod()\n"
    "nn = _NNMod()\n"
    "comm = _CommMod()\n"
    "app = _AppMod()\n"
    "time = _TimeMod()\n"
    "sys = _SysMod()\n"
    "gpio = _GpioMod()\n"
    "audio = _AudioMod()\n"
    "ble = _BleMod()\n";

static void register_maix_modules(void)
{
    py_Callbacks *cb = py_callbacks();
    cb->print = pk_print_cb;
    cb->flush = pk_flush_cb;
    cb->importfile = pk_importfile_cb;

    py_GlobalRef m = py_newmodule("_maix");
    py_bindfunc(m, "cam_read",     fn_cam_read);
    py_bindfunc(m, "cam_flip",     fn_cam_flip);
    py_bindfunc(m, "cam_zoom",     fn_cam_zoom);
    py_bindfunc(m, "disp_show",    fn_disp_show);
    py_bindfunc(m, "draw_rect",    fn_draw_rect);
    py_bindfunc(m, "draw_line",    fn_draw_line);
    py_bindfunc(m, "draw_circle",  fn_draw_circle);
    py_bindfunc(m, "draw_cross",   fn_draw_cross);
    py_bindfunc(m, "draw_string",  fn_draw_string);
    py_bindfunc(m, "find_blobs",   fn_find_blobs);
    py_bindfunc(m, "find_lines",   fn_find_lines);
    py_bindfunc(m, "find_edges",   fn_find_edges);
    py_bindfunc(m, "find_qrcodes", fn_find_qrcodes);
    py_bindfunc(m, "ai_detect",    fn_ai_detect);
    py_bindfunc(m, "img_save",     fn_img_save);
    py_bindfunc(m, "comm_report",  fn_comm_report);
    py_bindfunc(m, "need_exit",    fn_need_exit);
    py_bindfunc(m, "set_exit",     fn_set_exit);
    py_bindfunc(m, "ticks_ms",     fn_ticks_ms);
    py_bindfunc(m, "sleep_ms",     fn_sleep_ms);
    py_bindfunc(m, "fps",          fn_fps);
    py_bindfunc(m, "led",          fn_led);
    py_bindfunc(m, "mic_rms",      fn_mic_rms);
    py_bindfunc(m, "sys_ip",       fn_sys_ip);
    py_bindfunc(m, "sys_bat",      fn_sys_bat);
    py_bindfunc(m, "sys_mem",      fn_sys_mem);
    py_bindfunc(m, "gpio_set",      fn_gpio_set);
    py_bindfunc(m, "gpio_get",      fn_gpio_get);
    py_bindfunc(m, "ble_scan",      fn_ble_scan);
    py_bindfunc(m, "ble_devices",   fn_ble_devices);
    py_bindfunc(m, "ble_connect",   fn_ble_connect);
    py_bindfunc(m, "ble_disconnect",fn_ble_disconnect);
    py_bindfunc(m, "ble_status",    fn_ble_status);
    py_bindfunc(m, "ble_connected", fn_ble_connected);
    py_bindfunc(m, "ble_volume",    fn_ble_volume);

    py_GlobalRef maix_mod = py_newmodule("maix");
    if (!py_exec(k_maix_bootstrap_py, "<maix_init>", EXEC_MODE, maix_mod)) {
        char *tb = py_formatexc();
        if (tb) {
            ESP_LOGE(TAG, "maix bootstrap error:\n%s", tb);
            console_append(tb);
            free(tb);
        }
        py_clearexc(NULL);
    }
}

static void py_runner_task(void *arg)
{
    (void)arg;
    char *code = s_pending_code;
    s_pending_code = NULL;
    s_exit_req = false;
    s_running = true;
    s_fps_last_us = 0;
    s_fps_val = 0.0f;

    console_append("--- MaixPy Run: ");
    console_append(s_run_name);
    console_append(" ---\n");

    py_resetvm();
    register_maix_modules();

    if (code) {
        bool ok = py_exec(code, s_run_name, EXEC_MODE, NULL);
        if (!ok) {
            char *tb = py_formatexc();
            if (tb) {
                console_append(tb);
                console_append("\n");
                ESP_LOGW(TAG, "Python error in %s:\n%s", s_run_name, tb);
                free(tb);
            }
            py_clearexc(NULL);
        }
        free(code);
    }

    console_append("--- Stopped ---\n");
    s_running = false;
    s_py_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t maix_py_init(void)
{
    if (s_con_lock) return ESP_OK;
    s_con_lock = xSemaphoreCreateMutex();
    s_console = (char *)heap_caps_calloc(1, CONSOLE_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_py_fb = (uint16_t *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, sizeof(uint16_t),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_console || !s_py_fb) return ESP_ERR_NO_MEM;

    py_initialize();
    register_maix_modules();
    ESP_LOGI(TAG, "MaixPy v4 (PocketPy %s) ready in PSRAM", PK_VERSION);
    return ESP_OK;
}

void maix_py_set_frame_cb(maix_py_frame_cb_t cb)
{
    s_frame_cb = cb;
}

void maix_py_stop(void)
{
    if (!s_running) return;
    s_exit_req = true;
    for (int i = 0; i < 150 && s_running; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

esp_err_t maix_py_run_code(const char *code, const char *name)
{
    if (!code) return ESP_ERR_INVALID_ARG;
    maix_py_stop();
    if (s_running) return ESP_ERR_TIMEOUT;

    size_t len = strlen(code);
    s_pending_code = (char *)heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_pending_code) return ESP_ERR_NO_MEM;
    memcpy(s_pending_code, code, len + 1);
    strncpy(s_run_name, (name && name[0]) ? name : "<web_ide.py>", sizeof(s_run_name) - 1);
    s_run_name[sizeof(s_run_name) - 1] = '\0';

    BaseType_t ok = xTaskCreatePinnedToCore(py_runner_task, "maix_py", 24576, NULL, 5, &s_py_task, 1);
    if (ok != pdPASS) {
        free(s_pending_code);
        s_pending_code = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t maix_py_run_file(const char *path)
{
    if (!path) return ESP_ERR_INVALID_ARG;
    FILE *f = fopen(path, "rb");
    if (!f) return ESP_ERR_NOT_FOUND;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || sz > 128 * 1024) {
        fclose(f);
        return ESP_ERR_INVALID_SIZE;
    }
    char *buf = (char *)heap_caps_malloc((size_t)sz + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        fclose(f);
        return ESP_ERR_NO_MEM;
    }
    size_t rd = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    buf[rd] = '\0';
    esp_err_t err = maix_py_run_code(buf, path);
    free(buf);
    return err;
}

bool maix_py_is_running(void) { return s_running; }
const char *maix_py_running_name(void) { return s_run_name; }

void maix_py_console_clear(void)
{
    if (!s_con_lock || !s_console) return;
    xSemaphoreTake(s_con_lock, portMAX_DELAY);
    s_console_len = 0;
    s_console[0] = '\0';
    xSemaphoreGive(s_con_lock);
}

size_t maix_py_console_read(char *out, size_t out_cap)
{
    if (!out || out_cap == 0 || !s_con_lock || !s_console) return 0;
    xSemaphoreTake(s_con_lock, portMAX_DELAY);
    size_t n = s_console_len < out_cap - 1 ? s_console_len : out_cap - 1;
    memcpy(out, s_console, n);
    out[n] = '\0';
    xSemaphoreGive(s_con_lock);
    return n;
}

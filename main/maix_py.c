#include "maix_py.h"
#include "maix_ai.h"
#include "maix_ble.h"
#include "maix_camera.h"
#include "maix_comm.h"
#include "maix_cv.h"
#include "maix_filters.h"
#include "maix_hw.h"
#include "maix_radar.h"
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
    if (ok) {
        maix_filter_apply_active_pipeline(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    }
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

static maix_tinyml_task_t parse_task_str(const char *s)
{
    if (!s || !s[0]) return MAIX_TINYML_TASK_AUTO;
    if (strcmp(s, "classify") == 0 || strcmp(s, "classifier") == 0) return MAIX_TINYML_TASK_CLASSIFY;
    if (strcmp(s, "detect") == 0 || strcmp(s, "detector") == 0) return MAIX_TINYML_TASK_DETECT;
    if (strcmp(s, "raw") == 0 || strcmp(s, "tensor") == 0) return MAIX_TINYML_TASK_RAW;
    return MAIX_TINYML_TASK_AUTO;
}

static bool fn_ai_load(int argc, py_StackRef argv)
{
    if (argc < 1) return TypeError("ai_load(spec[, task])");
    const char *spec = py_tostr(py_arg(0));
    const char *task_s = (argc >= 2 && !py_isnone(py_arg(1))) ? py_tostr(py_arg(1)) : "auto";
    bool ok = maix_tinyml_load(spec, parse_task_str(task_s));
    py_newbool(py_retval(), ok);
    return true;
}

static bool fn_ai_unload(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_tinyml_unload();
    py_newnone(py_retval());
    return true;
}

static bool fn_ai_set_norm(int argc, py_StackRef argv)
{
    if (argc < 2) return TypeError("ai_set_norm(mean, scale[, bgr])");
    py_Ref ml = py_arg(0);
    py_Ref sl = py_arg(1);
    bool bgr = (argc >= 3) ? py_tobool(py_arg(2)) : false;
    if (py_isnone(ml) || py_isnone(sl)) {
        maix_tinyml_set_norm(NULL, NULL, bgr);
        py_newnone(py_retval());
        return true;
    }
    float mean[3] = {0.0f, 0.0f, 0.0f};
    float scale[3] = {1.0f / 255.0f, 1.0f / 255.0f, 1.0f / 255.0f};
    if (py_islist(ml) && py_list_len(ml) >= 1) {
        int n = py_list_len(ml);
        for (int i = 0; i < 3; i++) {
            py_f64 v = 0.0;
            py_castfloat(py_list_getitem(ml, i < n ? i : n - 1), &v);
            mean[i] = (float)v;
        }
    }
    if (py_islist(sl) && py_list_len(sl) >= 1) {
        int n = py_list_len(sl);
        for (int i = 0; i < 3; i++) {
            py_f64 v = 1.0;
            py_castfloat(py_list_getitem(sl, i < n ? i : n - 1), &v);
            scale[i] = (float)v;
        }
    }
    maix_tinyml_set_norm(mean, scale, bgr);
    py_newnone(py_retval());
    return true;
}

static bool fn_ai_list(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_tinyml_entry_t entries[24];
    int n = maix_tinyml_list_models(entries, 24);
    py_newlist(py_retval());
    for (int i = 0; i < n; i++) {
        py_newdict(py_r0());
        py_newstr(py_r1(), entries[i].name); py_dict_setitem_by_str(py_r0(), "name", py_r1());
        py_newstr(py_r1(), entries[i].path); py_dict_setitem_by_str(py_r0(), "path", py_r1());
        py_newstr(py_r1(), maix_tinyml_backend_name(entries[i].backend)); py_dict_setitem_by_str(py_r0(), "backend", py_r1());
        py_newstr(py_r1(), maix_tinyml_task_name(entries[i].task)); py_dict_setitem_by_str(py_r0(), "task", py_r1());
        py_newint(py_r1(), (py_i64)entries[i].size_kb); py_dict_setitem_by_str(py_r0(), "size_kb", py_r1());
        py_list_append(py_retval(), py_r0());
    }
    return true;
}

static bool fn_ai_info(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_tinyml_status_t st;
    maix_tinyml_get_status(&st);

    py_newdict(py_retval());
    py_newbool(py_r0(), st.loaded); py_dict_setitem_by_str(py_retval(), "loaded", py_r0());
    py_newstr(py_r0(), st.name); py_dict_setitem_by_str(py_retval(), "name", py_r0());
    py_newstr(py_r0(), st.path); py_dict_setitem_by_str(py_retval(), "path", py_r0());
    py_newstr(py_r0(), maix_tinyml_backend_name(st.backend)); py_dict_setitem_by_str(py_retval(), "backend", py_r0());
    py_newstr(py_r0(), maix_tinyml_task_name(st.task)); py_dict_setitem_by_str(py_retval(), "task", py_r0());
    py_newstr(py_r0(), maix_tensor_dtype_name(st.input.dtype)); py_dict_setitem_by_str(py_retval(), "in_dtype", py_r0());
    py_newstr(py_r0(), maix_tensor_dtype_name(st.output.dtype)); py_dict_setitem_by_str(py_retval(), "out_dtype", py_r0());
    py_newint(py_r0(), st.num_labels); py_dict_setitem_by_str(py_retval(), "num_labels", py_r0());
    py_newfloat(py_r0(), st.last_ms); py_dict_setitem_by_str(py_retval(), "last_ms", py_r0());
    py_newstr(py_r0(), st.error); py_dict_setitem_by_str(py_retval(), "error", py_r0());

    py_newlist(py_r0());
    for (int i = 0; i < st.input.ndims; i++) {
        py_newint(py_r1(), st.input.dims[i]);
        py_list_append(py_r0(), py_r1());
    }
    py_dict_setitem_by_str(py_retval(), "in_shape", py_r0());

    py_newlist(py_r0());
    for (int i = 0; i < st.output.ndims; i++) {
        py_newint(py_r1(), st.output.dims[i]);
        py_list_append(py_r0(), py_r1());
    }
    py_dict_setitem_by_str(py_retval(), "out_shape", py_r0());
    return true;
}

static bool fn_ai_detect(int argc, py_StackRef argv)
{
    if (argc < 2) return TypeError("ai_detect(spec, conf_th[, iou_th])");
    const char *spec = py_tostr(py_arg(0));
    py_f64 conf = 0.5;
    if (!py_castfloat(py_arg(1), &conf)) return false;
    py_f64 iou = 0.45;
    if (argc >= 3) py_castfloat(py_arg(2), &iou);

    maix_ai_det_t dets[16];
    float ms = 0.0f;
    int nd = 0;
    maix_ai_model_t resolved = maix_ai_resolve_model(spec);
    if (resolved == MAIX_AI_MODEL_CUSTOM) {
        nd = maix_tinyml_detect_spec(spec, s_py_fb, MAIX_CAM_W, MAIX_CAM_H, (float)conf, (float)iou, dets, 16, &ms);
    } else {
        nd = maix_ai_detect(resolved, s_py_fb, MAIX_CAM_W, MAIX_CAM_H, (float)conf, dets, 16, &ms);
    }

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

static bool fn_ai_classify(int argc, py_StackRef argv)
{
    if (argc < 1) return TypeError("ai_classify(spec[, top_k])");
    const char *spec = py_tostr(py_arg(0));
    int top_k = (argc >= 2) ? (int)py_toint(py_arg(1)) : 5;
    if (top_k < 1) top_k = 1;
    if (top_k > 10) top_k = 10;

    maix_cls_result_t cls[10];
    float ms = 0.0f;
    int nc = maix_tinyml_classify_spec(spec, s_py_fb, MAIX_CAM_W, MAIX_CAM_H, cls, top_k, &ms);

    py_newlist(py_retval());
    for (int i = 0; i < nc; i++) {
        py_newlist(py_r0());
        py_newint(py_r1(), cls[i].class_id); py_list_append(py_r0(), py_r1());
        py_newfloat(py_r1(), cls[i].score);  py_list_append(py_r0(), py_r1());
        py_newstr(py_r1(), cls[i].label);    py_list_append(py_r0(), py_r1());
        py_list_append(py_retval(), py_r0());
    }
    return true;
}

static bool fn_ai_infer(int argc, py_StackRef argv)
{
    py_Ref in_arg = (argc >= 1) ? py_arg(0) : NULL;
    int out_idx = (argc >= 2) ? (int)py_toint(py_arg(1)) : 0;

    float *in_buf = NULL;
    int in_len = 0;
    if (in_arg && !py_isnone(in_arg) && py_islist(in_arg)) {
        in_len = py_list_len(in_arg);
        if (in_len > 0) {
            if (in_len > 65536) in_len = 65536;
            in_buf = (float *)heap_caps_malloc((size_t)in_len * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!in_buf) {
                py_newlist(py_retval());
                return true;
            }
            for (int i = 0; i < in_len; i++) {
                py_f64 v = 0.0;
                py_castfloat(py_list_getitem(in_arg, i), &v);
                in_buf[i] = (float)v;
            }
        }
    }

    const int max_out = 4096;
    float *out_buf = (float *)heap_caps_malloc((size_t)max_out * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!out_buf) {
        if (in_buf) heap_caps_free(in_buf);
        py_newlist(py_retval());
        return true;
    }

    float ms = 0.0f;
    int n_out = maix_tinyml_infer_raw(in_buf, in_len, in_buf ? NULL : s_py_fb, MAIX_CAM_W, MAIX_CAM_H,
                                      out_idx, out_buf, max_out, &ms);
    if (in_buf) heap_caps_free(in_buf);

    py_newlist(py_retval());
    for (int i = 0; i < n_out; i++) {
        py_newfloat(py_r0(), out_buf[i]);
        py_list_append(py_retval(), py_r0());
    }
    heap_caps_free(out_buf);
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

/* MaixCAM 2 + Yahboom K230 native filter bindings */
static bool fn_flt_gaussian(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_gaussian(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_mean(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_mean(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_median(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    py_f64 pct = 0.5;
    if (argc >= 2 && !py_castfloat(py_arg(1), &pct)) return false;
    maix_flt_median(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz, (float)pct);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_mode(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_mode(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_midpoint(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    py_f64 bias = 0.5;
    if (argc >= 2 && !py_castfloat(py_arg(1), &bias)) return false;
    maix_flt_midpoint(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz, (float)bias);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_bilateral(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    py_f64 cs = 0.14, ss = 1.2;
    if (argc >= 2 && !py_castfloat(py_arg(1), &cs)) return false;
    if (argc >= 3 && !py_castfloat(py_arg(2), &ss)) return false;
    maix_flt_bilateral(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz, (float)cs, (float)ss);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_laplacian(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    bool sharpen = argc >= 2 ? py_tobool(py_arg(1)) : false;
    maix_flt_laplacian(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz, sharpen);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_morph(int argc, py_StackRef argv)
{
    int8_t k[9] = {0, -1, 0, -1, 5, -1, 0, -1, 0};
    if (argc >= 1 && py_islist(py_arg(0)) && py_list_len(py_arg(0)) >= 9) {
        for (int i = 0; i < 9; i++) {
            k[i] = (int8_t)py_toint(py_list_getitem(py_arg(0), i));
        }
    }
    py_f64 mul = 1.0;
    if (argc >= 2 && !py_castfloat(py_arg(1), &mul)) return false;
    int add = argc >= 3 ? (int)py_toint(py_arg(2)) : 0;
    maix_flt_morph3x3(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, k, (float)mul, add);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_erode(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_erode(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_dilate(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_dilate(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_open(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_open(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_close(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_close(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_histeq(int argc, py_StackRef argv)
{
    bool adaptive = argc >= 1 ? py_tobool(py_arg(0)) : false;
    py_f64 clip = 3.0;
    if (argc >= 2 && !py_castfloat(py_arg(1), &clip)) return false;
    maix_flt_histeq(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, adaptive, (float)clip);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_gamma_corr(int argc, py_StackRef argv)
{
    py_f64 g = 1.0, c = 1.0, b = 0.0;
    if (argc >= 1 && !py_castfloat(py_arg(0), &g)) return false;
    if (argc >= 2 && !py_castfloat(py_arg(1), &c)) return false;
    if (argc >= 3 && !py_castfloat(py_arg(2), &b)) return false;
    maix_flt_gamma_corr(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, (float)g, (float)c, (float)b);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_negate(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_flt_negate(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_binary(int argc, py_StackRef argv)
{
    bool inv = argc >= 2 ? py_tobool(py_arg(1)) : false;
    if (argc >= 1 && py_islist(py_arg(0)) && py_list_len(py_arg(0)) > 0) {
        py_Ref tlist = py_arg(0);
        maix_lab_thresh_t th[8];
        int n_th = 0;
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
        maix_flt_binary_lab(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, th, n_th, inv);
    } else {
        maix_flt_binary_otsu(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, inv);
    }
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_cartoon(int argc, py_StackRef argv)
{
    int sz = argc >= 1 ? (int)py_toint(py_arg(0)) : 1;
    maix_flt_cartoon(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, sz);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_canny(int argc, py_StackRef argv)
{
    int lo = argc >= 1 ? (int)py_toint(py_arg(0)) : 50;
    int hi = argc >= 2 ? (int)py_toint(py_arg(1)) : 120;
    maix_flt_canny(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, lo, hi);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_grayscale(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_flt_grayscale(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_rainbow(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_flt_rainbow(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_chrominvar(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_flt_chrominvar(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_illuminvar(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_flt_illuminvar(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_lens_corr(int argc, py_StackRef argv)
{
    py_f64 strength = 1.8, zoom = 1.0;
    if (argc >= 1 && !py_castfloat(py_arg(0), &strength)) return false;
    if (argc >= 2 && !py_castfloat(py_arg(1), &zoom)) return false;
    maix_flt_lens_corr(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, (float)strength, (float)zoom);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_linpolar(int argc, py_StackRef argv)
{
    bool rev = argc >= 1 ? py_tobool(py_arg(0)) : false;
    maix_flt_linpolar(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, rev);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_logpolar(int argc, py_StackRef argv)
{
    bool rev = argc >= 1 ? py_tobool(py_arg(0)) : false;
    maix_flt_logpolar(s_py_fb, MAIX_CAM_W, MAIX_CAM_H, rev);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_xor(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_cv_apply_xor_contrast(s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    py_newnone(py_retval());
    return true;
}

static bool fn_flt_preset(int argc, py_StackRef argv)
{
    if (argc >= 1) {
        const char *k = py_tostr(py_arg(0));
        maix_filter_apply_preset(maix_filter_from_key(k), s_py_fb, MAIX_CAM_W, MAIX_CAM_H);
    }
    py_newnone(py_retval());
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

static bool fn_radar_open(int argc, py_StackRef argv)
{
    bool en = (argc >= 1) ? py_tobool(py_arg(0)) : true;
    if (!en) {
        maix_radar_close_uart();
        maix_radar_close_wifi();
    }
    maix_radar_set_usb_pinned(en);
    py_newbool(py_retval(), true);
    return true;
}

static bool fn_radar_open_uart(int argc, py_StackRef argv)
{
    if (argc < 2) return ValueError("radar.open_uart(rx_pin, tx_pin, baud=115200)");
    int rx = (int)py_toint(py_arg(0));
    int tx = (int)py_toint(py_arg(1));
    int baud = (argc >= 3) ? (int)py_toint(py_arg(2)) : 115200;
    py_newbool(py_retval(), maix_radar_open_uart(rx, tx, baud) == ESP_OK);
    return true;
}

static bool fn_radar_open_wifi(int argc, py_StackRef argv)
{
    const char *host = (argc >= 1) ? py_tostr(py_arg(0)) : MR60_ESPHOME_DEFAULT_AP_IP;
    int port = (argc >= 2) ? (int)py_toint(py_arg(1)) : MR60_ESPHOME_API_PORT;
    bool join_ap = (argc >= 3) ? py_tobool(py_arg(2)) : false;
    py_newbool(py_retval(), maix_radar_open_wifi(host, (uint16_t)port, join_ap) == ESP_OK);
    return true;
}

static bool fn_radar_close_wifi(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_radar_close_wifi();
    py_newnone(py_retval());
    return true;
}

static bool fn_radar_clear_fall(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_radar_clear_fall();
    py_newnone(py_retval());
    return true;
}

static bool fn_radar_read(int argc, py_StackRef argv)
{
    (void)argc; (void)argv;
    maix_radar_state_t st;
    maix_radar_get_state(&st);
    py_newlist(py_retval());
    py_newbool(py_r0(), st.streaming);                       py_list_append(py_retval(), py_r0());
    py_newbool(py_r0(), st.sample.presence);                 py_list_append(py_retval(), py_r0());
    py_newbool(py_r0(), st.sample.fall || st.fall_latched);  py_list_append(py_retval(), py_r0());
    py_newint(py_r0(), st.sample.dist_cm);                   py_list_append(py_retval(), py_r0());
    py_newint(py_r0(), st.sample.vel_cms);                   py_list_append(py_retval(), py_r0());
    py_newint(py_r0(), st.sample.energy);                    py_list_append(py_retval(), py_r0());
    py_newint(py_r0(), st.sample.lux);                       py_list_append(py_retval(), py_r0());
    py_newfloat(py_r0(), st.fps_hz);                         py_list_append(py_retval(), py_r0());
    py_newstr(py_r0(), st.sample.model);                     py_list_append(py_retval(), py_r0());
    py_newstr(py_r0(), st.status);                           py_list_append(py_retval(), py_r0());
    py_newstr(py_r0(), mr60_proto_name(st.sample.proto));    py_list_append(py_retval(), py_r0());
    py_newfloat(py_r0(), st.sample.lux_f);                   py_list_append(py_retval(), py_r0());
    py_newint(py_r0(), st.sample.install_height_cm);         py_list_append(py_retval(), py_r0());
    py_newint(py_r0(), st.sample.height_threshold_cm);       py_list_append(py_retval(), py_r0());
    py_newint(py_r0(), st.sample.sensitivity);               py_list_append(py_retval(), py_r0());
    py_newstr(py_r0(), st.sample.node_ip);                   py_list_append(py_retval(), py_r0());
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
    "    def find_edges(self, edge_type=0, threshold=None, overlay=False):\n"
    "        if edge_type == 1:\n"
    "            lo, hi = (int(threshold[0]), int(threshold[1])) if isinstance(threshold, (tuple, list)) and len(threshold) >= 2 else (50, 120)\n"
    "            _maix.flt_canny(lo, hi)\n"
    "        else:\n"
    "            th = int(threshold[0]) if isinstance(threshold, (tuple, list)) and len(threshold) >= 1 else (int(threshold) if threshold is not None else (int(edge_type) if edge_type > 1 else 45))\n"
    "            _maix.find_edges(th, bool(overlay))\n"
    "        return self\n"
    "    def gaussian(self, size=1): _maix.flt_gaussian(int(size)); return self\n"
    "    def mean(self, size=1): _maix.flt_mean(int(size)); return self\n"
    "    def median(self, size=1, percentile=0.5): _maix.flt_median(int(size), float(percentile)); return self\n"
    "    def mode(self, size=1): _maix.flt_mode(int(size)); return self\n"
    "    def midpoint(self, size=1, bias=0.5): _maix.flt_midpoint(int(size), float(bias)); return self\n"
    "    def bilateral(self, size=1, color_sigma=0.14, space_sigma=1.2): _maix.flt_bilateral(int(size), float(color_sigma), float(space_sigma)); return self\n"
    "    def laplacian(self, size=1, sharpen=False): _maix.flt_laplacian(int(size), bool(sharpen)); return self\n"
    "    def sharpen(self): _maix.flt_laplacian(1, True); return self\n"
    "    def morph(self, size=1, kernel=None, mul=1.0, add=0): _maix.flt_morph(list(kernel) if kernel else [0,-1,0,-1,5,-1,0,-1,0], float(mul), int(add)); return self\n"
    "    def erode(self, size=1): _maix.flt_erode(int(size)); return self\n"
    "    def dilate(self, size=1): _maix.flt_dilate(int(size)); return self\n"
    "    def open(self, size=1): _maix.flt_open(int(size)); return self\n"
    "    def close(self, size=1): _maix.flt_close(int(size)); return self\n"
    "    def histeq(self, adaptive=False, clip_limit=3.0): _maix.flt_histeq(bool(adaptive), float(clip_limit)); return self\n"
    "    def gamma_corr(self, gamma=1.0, contrast=1.0, brightness=0.0): _maix.flt_gamma_corr(float(gamma), float(contrast), float(brightness)); return self\n"
    "    def negate(self): _maix.flt_negate(); return self\n"
    "    def invert(self): _maix.flt_negate(); return self\n"
    "    def binary(self, thresholds=None, invert=False):\n"
    "        ths = [list(t) for t in thresholds] if thresholds else None\n"
    "        _maix.flt_binary(ths, bool(invert))\n"
    "        return self\n"
    "    def cartoon(self, size=1): _maix.flt_cartoon(int(size)); return self\n"
    "    def chrominvar(self): _maix.flt_chrominvar(); return self\n"
    "    def illuminvar(self): _maix.flt_illuminvar(); return self\n"
    "    def lens_corr(self, strength=1.8, zoom=1.0): _maix.flt_lens_corr(float(strength), float(zoom)); return self\n"
    "    def linpolar(self, reverse=False): _maix.flt_linpolar(bool(reverse)); return self\n"
    "    def logpolar(self, reverse=False): _maix.flt_logpolar(bool(reverse)); return self\n"
    "    def to_grayscale(self): _maix.flt_grayscale(); return self\n"
    "    def to_rainbow(self): _maix.flt_rainbow(); return self\n"
    "    def to_ironbow(self): _maix.flt_rainbow(); return self\n"
    "    def xor_contrast(self): _maix.flt_xor(); return self\n"
    "    def filter(self, name): _maix.flt_preset(str(name)); return self\n"
    "    def find_qrcodes(self):\n"
    "        return _maix.find_qrcodes()\n"
    "    def save(self, path=''):\n"
    "        return _maix.img_save(str(path))\n"
    "\n"
    "class _ImageMod:\n"
    "    Color = _Color\n"
    "    EDGE_SIMPLE = 0\n"
    "    EDGE_CANNY = 1\n"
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
    "class _ClsObj:\n"
    "    def __init__(self, row):\n"
    "        self.class_id, self.score, self.label = row[0], row[1], row[2]\n"
    "    def __getitem__(self, i):\n"
    "        return (self.class_id, self.score, self.label)[i]\n"
    "\n"
    "class _Detector:\n"
    "    def __init__(self, model='face', mean=None, scale=None, bgr=False):\n"
    "        self.model = str(model)\n"
    "        ml = self.model.lower()\n"
    "        if ml.endswith('.espdl') or ml.endswith('.tflite') or ml.endswith('.mud'):\n"
    "            _maix.ai_load(self.model, 'detect')\n"
    "            if mean is not None and scale is not None:\n"
    "                _maix.ai_set_norm(list(mean), list(scale), bool(bgr))\n"
    "        self.labels = ['face'] if 'face' in ml else ['person']\n"
    "    def detect(self, img=None, conf_th=0.5, iou_th=0.45):\n"
    "        rows = _maix.ai_detect(self.model, float(conf_th), float(iou_th))\n"
    "        return [_DetObj(r) for r in rows]\n"
    "    def info(self): return _maix.ai_info()\n"
    "\n"
    "class _Classifier:\n"
    "    def __init__(self, model, mean=None, scale=None, bgr=False):\n"
    "        self.model = str(model)\n"
    "        _maix.ai_load(self.model, 'classify')\n"
    "        if mean is not None and scale is not None:\n"
    "            _maix.ai_set_norm(list(mean), list(scale), bool(bgr))\n"
    "    def classify(self, img=None, top_k=5):\n"
    "        rows = _maix.ai_classify(self.model, int(top_k))\n"
    "        return [_ClsObj(r) for r in rows]\n"
    "    def info(self): return _maix.ai_info()\n"
    "\n"
    "class _TinyMLModel:\n"
    "    def __init__(self, model, task='auto', mean=None, scale=None, bgr=False):\n"
    "        self.model = str(model)\n"
    "        self.loaded = _maix.ai_load(self.model, str(task))\n"
    "        if mean is not None and scale is not None:\n"
    "            _maix.ai_set_norm(list(mean), list(scale), bool(bgr))\n"
    "    def set_norm(self, mean, scale, bgr=False):\n"
    "        _maix.ai_set_norm(list(mean) if mean is not None else None, list(scale) if scale is not None else None, bool(bgr))\n"
    "    def info(self): return _maix.ai_info()\n"
    "    def infer(self, inputs=None, out_idx=0):\n"
    "        return _maix.ai_infer(list(inputs) if inputs is not None else None, int(out_idx))\n"
    "    def classify(self, img=None, top_k=5):\n"
    "        return [_ClsObj(r) for r in _maix.ai_classify(self.model, int(top_k))]\n"
    "    def detect(self, img=None, conf_th=0.5, iou_th=0.45):\n"
    "        return [_DetObj(r) for r in _maix.ai_detect(self.model, float(conf_th), float(iou_th))]\n"
    "    def unload(self): _maix.ai_unload()\n"
    "\n"
    "class _NNMod:\n"
    "    YOLO11 = _Detector\n"
    "    YOLOv8 = _Detector\n"
    "    Retinaface = _Detector\n"
    "    Detect = _Detector\n"
    "    Classifier = _Classifier\n"
    "    Model = _TinyMLModel\n"
    "    TinyML = _TinyMLModel\n"
    "    def list_models(self): return _maix.ai_list()\n"
    "    def info(self): return _maix.ai_info()\n"
    "    def unload(self): _maix.ai_unload()\n"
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
    "class _RadarMod:\n"
    "    def open(self): return _maix.radar_open(True)\n"
    "    def close(self): return _maix.radar_open(False)\n"
    "    def open_uart(self, rx, tx, baud=115200): return _maix.radar_open_uart(int(rx), int(tx), int(baud))\n"
    "    def open_wifi(self, host='192.168.4.1', port=6053, join_ap=False): return _maix.radar_open_wifi(str(host), int(port), bool(join_ap))\n"
    "    def close_wifi(self): _maix.radar_close_wifi()\n"
    "    def clear_fall(self): _maix.radar_clear_fall()\n"
    "    def read(self):\n"
    "        r = _maix.radar_read()\n"
    "        return {'streaming': r[0], 'presence': r[1], 'fall': r[2], 'dist_cm': r[3],\n"
    "                'vel_cms': r[4], 'energy': r[5], 'lux': r[6], 'hz': r[7],\n"
    "                'model': r[8], 'status': r[9], 'proto': r[10], 'lux_f': r[11],\n"
    "                'install_height_cm': r[12], 'height_threshold_cm': r[13],\n"
    "                'sensitivity': r[14], 'ip': r[15]}\n"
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
    "ble = _BleMod()\n"
    "radar = _RadarMod()\n";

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
    py_bindfunc(m, "ai_load",      fn_ai_load);
    py_bindfunc(m, "ai_unload",    fn_ai_unload);
    py_bindfunc(m, "ai_set_norm",  fn_ai_set_norm);
    py_bindfunc(m, "ai_list",      fn_ai_list);
    py_bindfunc(m, "ai_info",      fn_ai_info);
    py_bindfunc(m, "ai_detect",    fn_ai_detect);
    py_bindfunc(m, "ai_classify",  fn_ai_classify);
    py_bindfunc(m, "ai_infer",     fn_ai_infer);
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
    py_bindfunc(m, "radar_open",      fn_radar_open);
    py_bindfunc(m, "radar_open_uart", fn_radar_open_uart);
    py_bindfunc(m, "radar_open_wifi", fn_radar_open_wifi);
    py_bindfunc(m, "radar_close_wifi",fn_radar_close_wifi);
    py_bindfunc(m, "radar_clear_fall",fn_radar_clear_fall);
    py_bindfunc(m, "radar_read",      fn_radar_read);
    py_bindfunc(m, "flt_gaussian",  fn_flt_gaussian);
    py_bindfunc(m, "flt_mean",      fn_flt_mean);
    py_bindfunc(m, "flt_median",    fn_flt_median);
    py_bindfunc(m, "flt_mode",      fn_flt_mode);
    py_bindfunc(m, "flt_midpoint",  fn_flt_midpoint);
    py_bindfunc(m, "flt_bilateral", fn_flt_bilateral);
    py_bindfunc(m, "flt_laplacian", fn_flt_laplacian);
    py_bindfunc(m, "flt_morph",     fn_flt_morph);
    py_bindfunc(m, "flt_erode",     fn_flt_erode);
    py_bindfunc(m, "flt_dilate",    fn_flt_dilate);
    py_bindfunc(m, "flt_open",      fn_flt_open);
    py_bindfunc(m, "flt_close",     fn_flt_close);
    py_bindfunc(m, "flt_histeq",    fn_flt_histeq);
    py_bindfunc(m, "flt_gamma_corr",fn_flt_gamma_corr);
    py_bindfunc(m, "flt_negate",    fn_flt_negate);
    py_bindfunc(m, "flt_binary",    fn_flt_binary);
    py_bindfunc(m, "flt_cartoon",   fn_flt_cartoon);
    py_bindfunc(m, "flt_canny",     fn_flt_canny);
    py_bindfunc(m, "flt_grayscale", fn_flt_grayscale);
    py_bindfunc(m, "flt_rainbow",   fn_flt_rainbow);
    py_bindfunc(m, "flt_chrominvar",fn_flt_chrominvar);
    py_bindfunc(m, "flt_illuminvar",fn_flt_illuminvar);
    py_bindfunc(m, "flt_lens_corr", fn_flt_lens_corr);
    py_bindfunc(m, "flt_linpolar",  fn_flt_linpolar);
    py_bindfunc(m, "flt_logpolar",  fn_flt_logpolar);
    py_bindfunc(m, "flt_xor",       fn_flt_xor);
    py_bindfunc(m, "flt_preset",    fn_flt_preset);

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

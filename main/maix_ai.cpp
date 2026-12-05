#include "maix_ai.h"
#include "maix_hw.h"
#include "maix_tflm.h"
#include "maix_usb.h"

#include <algorithm>
#include <ctype.h>
#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <string>
#include <vector>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "dl_detect_yolo11_postprocessor.hpp"
#include "dl_image_preprocessor.hpp"
#include "dl_math.hpp"
#include "dl_model_base.hpp"
#include "dl_pose_yolo11_postprocessor.hpp"
#include "dl_tensor_base.hpp"
#include "human_face_detect.hpp"
#include "pedestrian_detect.hpp"

static const char *TAG = "maix_ai";

static SemaphoreHandle_t s_ai_lock = NULL;
static HumanFaceDetect *s_face_det = nullptr;
static PedestrianDetect *s_ped_det = nullptr;

typedef enum {
    ESPDL_YOLO_NONE = 0,
    ESPDL_YOLO11_DETECT,
    ESPDL_YOLO11_POSE,
    ESPDL_YOLO26_DETECT,
} espdl_yolo_kind_t;

/* Active unified TinyML session */
typedef struct {
    bool loaded;
    char spec[128];
    char path[128];
    char name[48];
    maix_tinyml_backend_t backend;
    maix_tinyml_task_t task;
    dl::Model *espdl_model;
    dl::image::ImagePreprocessor *espdl_preproc;
    dl::detect::DetectPostprocessor *espdl_post;
    espdl_yolo_kind_t espdl_yolo;
    maix_tflm_ctx_t *tflm_ctx;
    int input_count;
    int output_count;
    maix_tensor_info_t input;
    maix_tensor_info_t output;
    float mean[3];
    float scale[3];
    bool has_norm;
    bool bgr;
    float last_ms;
    char error[96];
} tinyml_session_t;

static const char *const k_coco80_labels[80] = {
    "person","bicycle","car","motorcycle","airplane","bus","train","truck","boat","traffic light",
    "fire hydrant","stop sign","parking meter","bench","bird","cat","dog","horse","sheep","cow",
    "elephant","bear","zebra","giraffe","backpack","umbrella","handbag","tie","suitcase","frisbee",
    "skis","snowboard","sports ball","kite","baseball bat","baseball glove","skateboard","surfboard","tennis racket","bottle",
    "wine glass","cup","fork","knife","spoon","bowl","banana","apple","sandwich","orange",
    "broccoli","carrot","hot dog","pizza","donut","cake","chair","couch","potted plant","bed",
    "dining table","toilet","tv","laptop","mouse","remote","keyboard","cell phone","microwave","oven",
    "toaster","sink","refrigerator","book","clock","vase","scissors","teddy bear","hair drier","toothbrush",
};

static tinyml_session_t s_tml = {};
static std::vector<std::string> s_labels;

static void load_default_coco80_labels(void)
{
    s_labels.clear();
    s_labels.reserve(80);
    for (int i = 0; i < 80; i++) s_labels.emplace_back(k_coco80_labels[i]);
}
static float *s_out_scratch = nullptr;
static int s_out_scratch_cap = 0;

static void ensure_lock(void)
{
    if (!s_ai_lock) {
        s_ai_lock = xSemaphoreCreateMutex();
    }
}

static inline int clamp_i(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float sigmoid_f(float x)
{
    if (x > 16.0f) return 1.0f;
    if (x < -16.0f) return 0.0f;
    return 1.0f / (1.0f + expf(-x));
}

static float *ensure_out_scratch(int numel)
{
    if (numel <= 0) return nullptr;
    if (numel > 1024 * 1024) numel = 1024 * 1024;
    if (s_out_scratch && s_out_scratch_cap >= numel) return s_out_scratch;
    if (s_out_scratch) {
        heap_caps_free(s_out_scratch);
        s_out_scratch = nullptr;
        s_out_scratch_cap = 0;
    }
    s_out_scratch = (float *)heap_caps_malloc((size_t)numel * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_out_scratch) s_out_scratch_cap = numel;
    return s_out_scratch;
}

static bool has_suffix_ci(const char *s, const char *suf)
{
    if (!s || !suf) return false;
    size_t sl = strlen(s), fl = strlen(suf);
    if (sl < fl) return false;
    return strcasecmp(s + sl - fl, suf) == 0;
}

static bool file_exists(const char *p)
{
    if (!p || !p[0]) return false;
    struct stat st;
    return (stat(p, &st) == 0 && S_ISREG(st.st_mode));
}

static void trim_str(char *s)
{
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == '\r' || s[n - 1] == '\n' || s[n - 1] == ' ' || s[n - 1] == '\t')) {
        s[--n] = '\0';
    }
    char *p = s;
    while (*p == ' ' || *p == '\t') p++;
    if (p != s) memmove(s, p, strlen(p) + 1);
}

static const char *basename_ptr(const char *p)
{
    if (!p) return "";
    const char *sl = strrchr(p, '/');
    return sl ? (sl + 1) : p;
}

static void join_dir_rel(const char *base_file, const char *rel, char *out, size_t cap)
{
    if (!rel || !rel[0]) {
        out[0] = '\0';
        return;
    }
    if (rel[0] == '/') {
        snprintf(out, cap, "%s", rel);
        return;
    }
    const char *sl = base_file ? strrchr(base_file, '/') : NULL;
    if (sl) {
        size_t dlen = (size_t)(sl - base_file);
        if (dlen >= cap - 2) dlen = cap - 2;
        memcpy(out, base_file, dlen);
        out[dlen] = '/';
        snprintf(out + dlen + 1, cap - dlen - 1, "%s", rel);
    } else {
        snprintf(out, cap, "%s", rel);
    }
}

static int parse_csv_floats(const char *s, float out[3])
{
    if (!s || !s[0]) return 0;
    int cnt = 0;
    const char *p = s;
    while (*p && cnt < 3) {
        while (*p == ' ' || *p == ',' || *p == '[' || *p == '(') p++;
        if (!*p || *p == ']' || *p == ')') break;
        char *ep = NULL;
        float v = strtof(p, &ep);
        if (ep == p) break;
        out[cnt++] = v;
        p = ep;
    }
    if (cnt == 1) {
        out[1] = out[0];
        out[2] = out[0];
    }
    return cnt;
}

static void load_labels_from_file(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) return;
    s_labels.clear();
    char line[96];
    while (fgets(line, sizeof(line), f) && s_labels.size() < 1000) {
        trim_str(line);
        if (!line[0]) continue;
        /* Strip optional "0: label" or "0 label" index prefix if numeric + ':' */
        char *colon = strchr(line, ':');
        if (colon && colon > line && colon - line <= 4) {
            bool all_dig = true;
            for (char *q = line; q < colon; q++) {
                if (!isdigit((unsigned char)*q)) { all_dig = false; break; }
            }
            if (all_dig) {
                char *lbl = colon + 1;
                while (*lbl == ' ' || *lbl == '\t') lbl++;
                if (*lbl) { s_labels.emplace_back(lbl); continue; }
            }
        }
        s_labels.emplace_back(line);
    }
    fclose(f);
}

static void load_labels_from_csv(const char *csv)
{
    if (!csv || !csv[0]) return;
    s_labels.clear();
    const char *p = csv;
    while (*p && s_labels.size() < 1000) {
        while (*p == ' ' || *p == ',' || *p == '[' || *p == ']' || *p == '\'' || *p == '"') p++;
        if (!*p) break;
        const char *st = p;
        while (*p && *p != ',' && *p != ']') p++;
        std::string item(st, (size_t)(p - st));
        while (!item.empty() && (item.back() == ' ' || item.back() == '\'' || item.back() == '"')) item.pop_back();
        if (!item.empty()) s_labels.push_back(item);
    }
}

static void try_load_sidecar_labels(const char *model_path)
{
    if (!model_path || !model_path[0]) return;
    char stem[128];
    snprintf(stem, sizeof(stem), "%s", model_path);
    char *dot = strrchr(stem, '.');
    if (dot) *dot = '\0';

    char cand[160];
    snprintf(cand, sizeof(cand), "%s.txt", stem);
    if (file_exists(cand)) { load_labels_from_file(cand); return; }

    snprintf(cand, sizeof(cand), "%s.labels.txt", stem);
    if (file_exists(cand)) { load_labels_from_file(cand); return; }

    snprintf(cand, sizeof(cand), "%s_labels.txt", stem);
    if (file_exists(cand)) { load_labels_from_file(cand); return; }
}

extern "C" const char *maix_tinyml_backend_name(maix_tinyml_backend_t b)
{
    switch (b) {
    case MAIX_TINYML_BACKEND_BUILTIN_FACE: return "ESP-DL Face";
    case MAIX_TINYML_BACKEND_BUILTIN_PED:  return "ESP-DL Person";
    case MAIX_TINYML_BACKEND_ESPDL:        return "ESP-DL";
    case MAIX_TINYML_BACKEND_TFLM:         return "TFLite";
    default:                               return "None";
    }
}

extern "C" const char *maix_tinyml_task_name(maix_tinyml_task_t t)
{
    switch (t) {
    case MAIX_TINYML_TASK_CLASSIFY: return "classify";
    case MAIX_TINYML_TASK_DETECT:   return "detect";
    case MAIX_TINYML_TASK_RAW:      return "raw";
    default:                        return "auto";
    }
}

extern "C" const char *maix_tensor_dtype_name(maix_tensor_dtype_t d)
{
    switch (d) {
    case MAIX_TENSOR_DTYPE_F32: return "f32";
    case MAIX_TENSOR_DTYPE_I8:  return "i8";
    case MAIX_TENSOR_DTYPE_U8:  return "u8";
    case MAIX_TENSOR_DTYPE_I16: return "i16";
    case MAIX_TENSOR_DTYPE_I32: return "i32";
    default:                    return "?";
    }
}

/* ==================== Built-in ESP-DL Detectors ==================== */

static int run_builtin_detect_locked(maix_ai_model_t model, const uint16_t *rgb565, int w, int h,
                                     float conf_th, maix_ai_det_t *out_dets, int max_dets,
                                     float *out_infer_ms)
{
    int64_t t0 = esp_timer_get_time();
    int count = 0;

    dl::image::img_t img;
    img.data = (void *)rgb565;
    img.width = w;
    img.height = h;
    img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;

    if (model == MAIX_AI_MODEL_FACE) {
        if (!s_face_det) {
            ESP_LOGI(TAG, "Loading on-device ESP-DL HumanFaceDetect (MSRMNP_S8_V1)...");
            s_face_det = new HumanFaceDetect(HumanFaceDetect::MSRMNP_S8_V1, false);
        }
        if (conf_th > 0.05f && conf_th < 0.99f) {
            s_face_det->set_score_thr(conf_th, 0);
            s_face_det->set_score_thr(conf_th, 1);
        }
        auto &res = s_face_det->run(img);
        for (const auto &r : res) {
            if (count >= max_dets) break;
            if (r.box.size() < 4) continue;
            maix_ai_det_t &d = out_dets[count++];
            memset(&d, 0, sizeof(d));
            int x1 = clamp_i(r.box[0], 0, w - 1);
            int y1 = clamp_i(r.box[1], 0, h - 1);
            int x2 = clamp_i(r.box[2], 0, w - 1);
            int y2 = clamp_i(r.box[3], 0, h - 1);
            d.x = x1;
            d.y = y1;
            d.w = x2 - x1;
            d.h = y2 - y1;
            d.class_id = 0;
            d.score = r.score;
            strncpy(d.label, "face", sizeof(d.label) - 1);
            int kp_n = (int)r.keypoint.size();
            if (kp_n > 10) kp_n = 10;
            d.num_keypoints = kp_n / 2;
            for (int i = 0; i < kp_n; i++) {
                d.keypoints[i] = r.keypoint[i];
            }
        }
    } else {
        if (!s_ped_det) {
            ESP_LOGI(TAG, "Loading on-device ESP-DL PedestrianDetect (PICO_S8_V1)...");
            s_ped_det = new PedestrianDetect(PedestrianDetect::PICO_S8_V1, false);
        }
        if (conf_th > 0.05f && conf_th < 0.99f) {
            s_ped_det->set_score_thr(conf_th, 0);
        }
        auto &res = s_ped_det->run(img);
        for (const auto &r : res) {
            if (count >= max_dets) break;
            if (r.box.size() < 4) continue;
            maix_ai_det_t &d = out_dets[count++];
            memset(&d, 0, sizeof(d));
            int x1 = clamp_i(r.box[0], 0, w - 1);
            int y1 = clamp_i(r.box[1], 0, h - 1);
            int x2 = clamp_i(r.box[2], 0, w - 1);
            int y2 = clamp_i(r.box[3], 0, h - 1);
            d.x = x1;
            d.y = y1;
            d.w = x2 - x1;
            d.h = y2 - y1;
            d.class_id = r.category;
            d.score = r.score;
            strncpy(d.label, "person", sizeof(d.label) - 1);
        }
    }

    int64_t dt_us = esp_timer_get_time() - t0;
    if (out_infer_ms) *out_infer_ms = (float)dt_us / 1000.0f;
    return count;
}

extern "C" int maix_ai_detect(maix_ai_model_t model, const uint16_t *rgb565, int w, int h,
                              float conf_th, maix_ai_det_t *out_dets, int max_dets,
                              float *out_infer_ms)
{
    if (!rgb565 || !out_dets || max_dets <= 0 || w <= 0 || h <= 0) return 0;
    if (model == MAIX_AI_MODEL_CUSTOM) {
        return maix_tinyml_detect(rgb565, w, h, conf_th, 0.45f, out_dets, max_dets, out_infer_ms);
    }
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    int count = run_builtin_detect_locked(model, rgb565, w, h, conf_th, out_dets, max_dets, out_infer_ms);
    xSemaphoreGive(s_ai_lock);
    return count;
}

/* ==================== .mud Manifest Parser ==================== */

extern "C" bool maix_ai_parse_mud(const char *mud_path, maix_mud_info_t *out)
{
    if (!mud_path || !out) return false;
    memset(out, 0, sizeof(*out));
    out->scale[0] = out->scale[1] = out->scale[2] = 1.0f / 255.0f;
    FILE *f = fopen(mud_path, "r");
    if (!f) return false;

    char line[256];
    char raw_model[128] = {0};
    char raw_espdl[128] = {0};
    char raw_tflite[128] = {0};

    while (fgets(line, sizeof(line), f)) {
        trim_str(line);
        if (line[0] == '\0' || line[0] == '#' || line[0] == ';' || line[0] == '[') continue;
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        char *k = line;
        char *v = eq + 1;
        trim_str(k);
        trim_str(v);

        if (strcasecmp(k, "model_type") == 0 || strcasecmp(k, "type") == 0) {
            strncpy(out->model_type, v, sizeof(out->model_type) - 1);
        } else if (strcasecmp(k, "task") == 0) {
            if (strcasecmp(v, "classify") == 0 || strcasecmp(v, "classifier") == 0) out->task = MAIX_TINYML_TASK_CLASSIFY;
            else if (strcasecmp(v, "detect") == 0 || strcasecmp(v, "detector") == 0) out->task = MAIX_TINYML_TASK_DETECT;
            else if (strcasecmp(v, "raw") == 0 || strcasecmp(v, "tensor") == 0) out->task = MAIX_TINYML_TASK_RAW;
        } else if (strcasecmp(k, "espdl") == 0 || strcasecmp(k, "p4") == 0) {
            strncpy(raw_espdl, v, sizeof(raw_espdl) - 1);
        } else if (strcasecmp(k, "tflite") == 0) {
            strncpy(raw_tflite, v, sizeof(raw_tflite) - 1);
        } else if (strcasecmp(k, "model") == 0 || strcasecmp(k, "bin") == 0) {
            strncpy(raw_model, v, sizeof(raw_model) - 1);
        } else if (strcasecmp(k, "mean") == 0) {
            if (parse_csv_floats(v, out->mean) > 0) out->has_norm = true;
        } else if (strcasecmp(k, "scale") == 0) {
            if (parse_csv_floats(v, out->scale) > 0) out->has_norm = true;
        } else if (strcasecmp(k, "std") == 0) {
            float sv[3] = {1.0f, 1.0f, 1.0f};
            if (parse_csv_floats(v, sv) > 0) {
                for (int i = 0; i < 3; i++) out->scale[i] = (sv[i] != 0.0f) ? (1.0f / sv[i]) : 1.0f;
                out->has_norm = true;
            }
        } else if (strcasecmp(k, "input_type") == 0 || strcasecmp(k, "color") == 0) {
            if (strcasecmp(v, "bgr") == 0) out->bgr = true;
        } else if (strcasecmp(k, "labels") == 0) {
            if (has_suffix_ci(v, ".txt")) {
                join_dir_rel(mud_path, v, out->labels_file, sizeof(out->labels_file));
            } else {
                strncpy(out->labels_raw, v, sizeof(out->labels_raw) - 1);
            }
        } else if (strcasecmp(k, "labels_file") == 0) {
            join_dir_rel(mud_path, v, out->labels_file, sizeof(out->labels_file));
        }
    }
    fclose(f);

    /* Prefer .espdl on P4 if both .espdl and .tflite are declared */
    const char *chosen = raw_espdl[0] ? raw_espdl : (raw_tflite[0] ? raw_tflite : raw_model);
    if (chosen[0]) {
        join_dir_rel(mud_path, chosen, out->model_path, sizeof(out->model_path));
    }

    if (out->task == MAIX_TINYML_TASK_AUTO && out->model_type[0]) {
        char low[24] = {0};
        for (size_t i = 0; i < sizeof(low) - 1 && out->model_type[i]; i++) {
            low[i] = (char)tolower((unsigned char)out->model_type[i]);
        }
        if (strstr(low, "yolo") || strstr(low, "det") || strstr(low, "ssd") || strstr(low, "face")) {
            out->task = MAIX_TINYML_TASK_DETECT;
        } else if (strstr(low, "cls") || strstr(low, "class") || strstr(low, "mobile") || strstr(low, "res")) {
            out->task = MAIX_TINYML_TASK_CLASSIFY;
        }
    }

    strncpy(out->name, basename_ptr(mud_path), sizeof(out->name) - 1);
    out->valid = true;
    return true;
}

extern "C" maix_ai_model_t maix_ai_resolve_model(const char *model_spec)
{
    if (!model_spec || !model_spec[0]) return MAIX_AI_MODEL_FACE;
    if (has_suffix_ci(model_spec, ".espdl") || has_suffix_ci(model_spec, ".tflite")) {
        return MAIX_AI_MODEL_CUSTOM;
    }
    if (has_suffix_ci(model_spec, ".mud")) {
        maix_mud_info_t mud;
        if (maix_ai_parse_mud(model_spec, &mud) && mud.model_path[0] && file_exists(mud.model_path)) {
            return MAIX_AI_MODEL_CUSTOM;
        }
        if (mud.valid && (strstr(mud.model_type, "yolo") || strstr(mud.labels_raw, "person"))) {
            return MAIX_AI_MODEL_PEDESTRIAN;
        }
        return MAIX_AI_MODEL_FACE;
    }
    char low[64] = {0};
    for (size_t i = 0; i < sizeof(low) - 1 && model_spec[i]; i++) {
        low[i] = (char)tolower((unsigned char)model_spec[i]);
    }
    if (strstr(low, "person") || strstr(low, "ped") || strstr(low, "yolo") || strstr(low, "human_body")) {
        return MAIX_AI_MODEL_PEDESTRIAN;
    }
    return MAIX_AI_MODEL_FACE;
}

/* ==================== ESP-DL Generic Tensor Helpers ==================== */

static maix_tensor_dtype_t map_espdl_dtype(dl::dtype_t d)
{
    switch (d) {
    case dl::DATA_TYPE_FLOAT: return MAIX_TENSOR_DTYPE_F32;
    case dl::DATA_TYPE_INT8:  return MAIX_TENSOR_DTYPE_I8;
    case dl::DATA_TYPE_UINT8: return MAIX_TENSOR_DTYPE_U8;
    case dl::DATA_TYPE_INT16: return MAIX_TENSOR_DTYPE_I16;
    case dl::DATA_TYPE_INT32: return MAIX_TENSOR_DTYPE_I32;
    default:                  return MAIX_TENSOR_DTYPE_UNKNOWN;
    }
}

static dl::TensorBase *espdl_get_tensor_by_idx(std::map<std::string, dl::TensorBase *> &m, int idx, std::string *out_name)
{
    if (idx < 0) return nullptr;
    int i = 0;
    for (auto &kv : m) {
        if (i == idx) {
            if (out_name) *out_name = kv.first;
            return kv.second;
        }
        i++;
    }
    return nullptr;
}

static void espdl_fill_tensor_info(dl::TensorBase *t, const std::string &name, maix_tensor_info_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!t) return;
    int nd = (int)t->shape.size();
    if (nd > 4) nd = 4;
    out->ndims = nd;
    int numel = nd > 0 ? 1 : 0;
    for (int i = 0; i < nd; i++) {
        out->dims[i] = t->shape[i];
        numel *= t->shape[i];
    }
    out->numel = numel > 0 ? numel : t->size;
    out->dtype = map_espdl_dtype(t->dtype);
    out->exponent = (int)t->exponent;
    out->scale = ldexpf(1.0f, out->exponent);
    out->zero_point = 0;
    snprintf(out->name, sizeof(out->name), "%s", name.c_str());
}

static inline void espdl_write_val(dl::TensorBase *t, int idx, float real_v, float inv_scale)
{
    switch (t->dtype) {
    case dl::DATA_TYPE_FLOAT:
        ((float *)t->data)[idx] = real_v;
        break;
    case dl::DATA_TYPE_INT8: {
        int q = (int)lrintf(real_v * inv_scale);
        ((int8_t *)t->data)[idx] = (int8_t)clamp_i(q, -128, 127);
        break;
    }
    case dl::DATA_TYPE_UINT8: {
        int q = (int)lrintf(real_v * inv_scale);
        ((uint8_t *)t->data)[idx] = (uint8_t)clamp_i(q, 0, 255);
        break;
    }
    case dl::DATA_TYPE_INT16: {
        int q = (int)lrintf(real_v * inv_scale);
        ((int16_t *)t->data)[idx] = (int16_t)clamp_i(q, -32768, 32767);
        break;
    }
    default:
        break;
    }
}

static bool espdl_set_input_f32(dl::TensorBase *t, const float *vals, int count)
{
    if (!t || !t->data || !vals || count <= 0) return false;
    int numel = 1;
    for (int d : t->shape) numel *= d;
    if (numel <= 0) numel = t->size;
    int n = count < numel ? count : numel;
    float inv_sc = ldexpf(1.0f, -(int)t->exponent);
    for (int i = 0; i < n; i++) espdl_write_val(t, i, vals[i], inv_sc);
    for (int i = n; i < numel; i++) espdl_write_val(t, i, 0.0f, inv_sc);
    return true;
}

static bool espdl_set_input_rgb565(dl::TensorBase *t, const uint16_t *rgb565, int src_w, int src_h,
                                   const float mean[3], const float scale[3], bool has_norm, bool bgr)
{
    if (!t || !t->data || !rgb565 || src_w <= 0 || src_h <= 0) return false;
    int H = 0, W = 0, C = 0;
    bool nchw = false;
    if (t->shape.size() == 4) {
        int d1 = t->shape[1], d2 = t->shape[2], d3 = t->shape[3];
        if ((d3 == 1 || d3 == 3) && d1 > 4 && d2 > 4) {
            H = d1; W = d2; C = d3; nchw = false;
        } else if ((d1 == 1 || d1 == 3) && d2 > 4 && d3 > 4) {
            C = d1; H = d2; W = d3; nchw = true;
        } else {
            return false;
        }
    } else if (t->shape.size() == 3) {
        int d0 = t->shape[0], d1 = t->shape[1], d2 = t->shape[2];
        if (d2 == 1 || d2 == 3) { H = d0; W = d1; C = d2; nchw = false; }
        else if (d0 == 1 || d0 == 3) { C = d0; H = d1; W = d2; nchw = true; }
        else return false;
    } else {
        return false;
    }

    int exp_v = (int)t->exponent;
    float q_scale = ldexpf(1.0f, exp_v);
    float inv_sc = ldexpf(1.0f, -exp_v);

    float m[3] = {0.0f, 0.0f, 0.0f};
    float s[3] = {1.0f / 255.0f, 1.0f / 255.0f, 1.0f / 255.0f};
    if (has_norm && mean && scale) {
        for (int c = 0; c < 3; c++) { m[c] = mean[c]; s[c] = scale[c]; }
    } else if (t->dtype == dl::DATA_TYPE_INT8 || t->dtype == dl::DATA_TYPE_INT16) {
        float max_repr = ((t->dtype == dl::DATA_TYPE_INT8) ? 127.0f : 32767.0f) * q_scale;
        if (max_repr > 10.0f) {
            for (int c = 0; c < 3; c++) { m[c] = 128.0f; s[c] = 1.0f; }
        } else if (max_repr > 1.5f) {
            /* Typical ImageNet / [-2..2] range */
            for (int c = 0; c < 3; c++) { m[c] = 127.5f; s[c] = 1.0f / 127.5f; }
        } else {
            for (int c = 0; c < 3; c++) { m[c] = 0.0f; s[c] = 1.0f / 255.0f; }
        }
    }

    int plane = H * W;
    for (int y = 0; y < H; y++) {
        int sy = (y * src_h) / H;
        if (sy >= src_h) sy = src_h - 1;
        const uint16_t *row = rgb565 + sy * src_w;
        for (int x = 0; x < W; x++) {
            int sx = (x * src_w) / W;
            if (sx >= src_w) sx = src_w - 1;
            uint16_t p = row[sx];
            int r = (p >> 8) & 0xF8; r |= r >> 5;
            int g = (p >> 3) & 0xFC; g |= g >> 6;
            int b = (p << 3) & 0xF8; b |= b >> 5;

            int pix = y * W + x;
            if (C == 1) {
                int gray = (r * 77 + g * 150 + b * 29) >> 8;
                espdl_write_val(t, pix, ((float)gray - m[0]) * s[0], inv_sc);
            } else {
                int ch[3] = { bgr ? b : r, g, bgr ? r : b };
                for (int c = 0; c < 3; c++) {
                    int dst_idx = nchw ? (c * plane + pix) : (pix * 3 + c);
                    espdl_write_val(t, dst_idx, ((float)ch[c] - m[c]) * s[c], inv_sc);
                }
            }
        }
    }
    return true;
}

static int espdl_get_output_f32(dl::TensorBase *t, float *out, int max_count)
{
    if (!t || !t->data || !out || max_count <= 0) return -1;
    int numel = 1;
    for (int d : t->shape) numel *= d;
    if (numel <= 0) numel = t->size;
    int n = numel < max_count ? numel : max_count;
    float sc = ldexpf(1.0f, (int)t->exponent);

    switch (t->dtype) {
    case dl::DATA_TYPE_FLOAT:
        memcpy(out, t->data, (size_t)n * sizeof(float));
        return n;
    case dl::DATA_TYPE_INT8: {
        const int8_t *p = (const int8_t *)t->data;
        for (int i = 0; i < n; i++) out[i] = (float)p[i] * sc;
        return n;
    }
    case dl::DATA_TYPE_UINT8: {
        const uint8_t *p = (const uint8_t *)t->data;
        for (int i = 0; i < n; i++) out[i] = (float)p[i] * sc;
        return n;
    }
    case dl::DATA_TYPE_INT16: {
        const int16_t *p = (const int16_t *)t->data;
        for (int i = 0; i < n; i++) out[i] = (float)p[i] * sc;
        return n;
    }
    case dl::DATA_TYPE_INT32: {
        const int32_t *p = (const int32_t *)t->data;
        for (int i = 0; i < n; i++) out[i] = (float)p[i];
        return n;
    }
    default:
        return -1;
    }
}

/* ==================== Model Discovery & Lifecycle ==================== */

extern "C" int maix_tinyml_list_models(maix_tinyml_entry_t *out, int max_entries)
{
    if (!out || max_entries <= 0) return 0;
    int cnt = 0;

    /* Built-in ESP-DL models always listed first */
    if (cnt < max_entries) {
        memset(&out[cnt], 0, sizeof(out[cnt]));
        snprintf(out[cnt].name, sizeof(out[cnt].name), "Face Detect (Built-in)");
        snprintf(out[cnt].path, sizeof(out[cnt].path), "face");
        out[cnt].backend = MAIX_TINYML_BACKEND_BUILTIN_FACE;
        out[cnt].task = MAIX_TINYML_TASK_DETECT;
        cnt++;
    }
    if (cnt < max_entries) {
        memset(&out[cnt], 0, sizeof(out[cnt]));
        snprintf(out[cnt].name, sizeof(out[cnt].name), "Person Detect (Built-in)");
        snprintf(out[cnt].path, sizeof(out[cnt].path), "person");
        out[cnt].backend = MAIX_TINYML_BACKEND_BUILTIN_PED;
        out[cnt].task = MAIX_TINYML_TASK_DETECT;
        cnt++;
    }

    const char *dirs[3] = { MAIX_SD_ROOT "/models", MAIX_P4_DISK_ROOT "/models", MAIX_SPIFFS_ROOT };
    for (int d = 0; d < 3 && cnt < max_entries; d++) {
        DIR *dir = opendir(dirs[d]);
        if (!dir) continue;
        struct dirent *ent;
        while ((ent = readdir(dir)) != NULL && cnt < max_entries) {
            if (ent->d_name[0] == '.') continue;
            bool is_mud = has_suffix_ci(ent->d_name, ".mud");
            bool is_espdl = has_suffix_ci(ent->d_name, ".espdl");
            bool is_tflite = has_suffix_ci(ent->d_name, ".tflite");
            if (!is_mud && !is_espdl && !is_tflite) continue;

            maix_tinyml_entry_t &e = out[cnt];
            memset(&e, 0, sizeof(e));
            snprintf(e.path, sizeof(e.path), "%s/%s", dirs[d], ent->d_name);
            snprintf(e.name, sizeof(e.name), "%s", ent->d_name);

            struct stat st;
            if (stat(e.path, &st) == 0) {
                e.size_kb = (uint32_t)((st.st_size + 1023) / 1024);
            }

            if (is_mud) {
                maix_mud_info_t mud;
                if (maix_ai_parse_mud(e.path, &mud)) {
                    e.task = mud.task;
                    if (has_suffix_ci(mud.model_path, ".tflite")) e.backend = MAIX_TINYML_BACKEND_TFLM;
                    else e.backend = MAIX_TINYML_BACKEND_ESPDL;
                    if (stat(mud.model_path, &st) == 0) {
                        e.size_kb = (uint32_t)((st.st_size + 1023) / 1024);
                    }
                } else {
                    e.backend = MAIX_TINYML_BACKEND_ESPDL;
                }
            } else if (is_espdl) {
                e.backend = MAIX_TINYML_BACKEND_ESPDL;
                e.task = MAIX_TINYML_TASK_AUTO;
            } else {
                e.backend = MAIX_TINYML_BACKEND_TFLM;
                e.task = MAIX_TINYML_TASK_AUTO;
            }
            cnt++;
        }
        closedir(dir);
    }
    return cnt;
}

static void unload_locked(void)
{
    if (s_tml.espdl_post) {
        delete s_tml.espdl_post;
        s_tml.espdl_post = nullptr;
    }
    if (s_tml.espdl_preproc) {
        delete s_tml.espdl_preproc;
        s_tml.espdl_preproc = nullptr;
    }
    if (s_tml.espdl_model) {
        delete s_tml.espdl_model;
        s_tml.espdl_model = nullptr;
    }
    if (s_tml.tflm_ctx) {
        maix_tflm_unload(s_tml.tflm_ctx);
        s_tml.tflm_ctx = nullptr;
    }
    s_labels.clear();
    memset(&s_tml, 0, sizeof(s_tml));
}

static maix_tinyml_task_t infer_task_from_tensors(const maix_tensor_info_t &out_t, int out_cnt)
{
    /* TFLite SSD DetectionPostprocess exports 4 outputs: boxes, classes, scores, count */
    if (out_cnt >= 4 && out_t.ndims >= 2 && out_t.dims[out_t.ndims - 1] == 4) {
        return MAIX_TINYML_TASK_DETECT;
    }
    /* YOLO / detector 3D outputs [1, 4+C, N] or [1, N, 4+C] / [1, N, 5+C] */
    if (out_t.ndims == 3 && out_t.dims[0] == 1 && out_t.dims[1] >= 5 && out_t.dims[2] >= 5) {
        return MAIX_TINYML_TASK_DETECT;
    }
    /* Classification logits [1, C] or [C] with C >= 2 */
    if ((out_t.ndims == 2 && out_t.dims[0] == 1 && out_t.dims[1] >= 2) ||
        (out_t.ndims == 1 && out_t.dims[0] >= 2)) {
        return MAIX_TINYML_TASK_CLASSIFY;
    }
    return MAIX_TINYML_TASK_RAW;
}

static bool resolve_model_file_path(const char *spec, char *resolved, size_t cap)
{
    if (!spec || !spec[0]) return false;
    if (file_exists(spec)) {
        snprintf(resolved, cap, "%s", spec);
        return true;
    }
    char cand[160];
    snprintf(cand, sizeof(cand), MAIX_SD_ROOT "/models/%s", spec);
    if (file_exists(cand)) {
        snprintf(resolved, cap, "%s", cand);
        return true;
    }
    snprintf(cand, sizeof(cand), MAIX_P4_DISK_ROOT "/models/%s", spec);
    if (file_exists(cand)) {
        snprintf(resolved, cap, "%s", cand);
        return true;
    }
    snprintf(cand, sizeof(cand), MAIX_SPIFFS_ROOT "/%s", spec);
    if (file_exists(cand)) {
        snprintf(resolved, cap, "%s", cand);
        return true;
    }
    return false;
}

static bool load_locked(const char *spec, maix_tinyml_task_t task_hint)
{
    if (!spec || !spec[0]) return false;

    /* Fast path if already loaded with same spec */
    if (s_tml.loaded && strcmp(s_tml.spec, spec) == 0) {
        if (task_hint != MAIX_TINYML_TASK_AUTO) s_tml.task = task_hint;
        return true;
    }

    unload_locked();
    snprintf(s_tml.spec, sizeof(s_tml.spec), "%s", spec);

    /* Built-in shortcuts */
    if (strcasecmp(spec, "face") == 0 || strcasecmp(spec, "retinaface") == 0) {
        s_tml.loaded = true;
        snprintf(s_tml.path, sizeof(s_tml.path), "face");
        snprintf(s_tml.name, sizeof(s_tml.name), "Face Detect");
        s_tml.backend = MAIX_TINYML_BACKEND_BUILTIN_FACE;
        s_tml.task = MAIX_TINYML_TASK_DETECT;
        s_tml.input_count = 1;
        s_tml.output_count = 1;
        s_labels.push_back("face");
        return true;
    }
    if (strcasecmp(spec, "person") == 0 || strcasecmp(spec, "pedestrian") == 0) {
        s_tml.loaded = true;
        snprintf(s_tml.path, sizeof(s_tml.path), "person");
        snprintf(s_tml.name, sizeof(s_tml.name), "Person Detect");
        s_tml.backend = MAIX_TINYML_BACKEND_BUILTIN_PED;
        s_tml.task = MAIX_TINYML_TASK_DETECT;
        s_tml.input_count = 1;
        s_tml.output_count = 1;
        s_labels.push_back("person");
        return true;
    }

    char resolved[160] = {0};
    if (!resolve_model_file_path(spec, resolved, sizeof(resolved))) {
        /* Fallback for MaixPy compatibility when user writes nn.YOLO11('yolo11') without file */
        maix_ai_model_t fb = maix_ai_resolve_model(spec);
        if (fb == MAIX_AI_MODEL_FACE || fb == MAIX_AI_MODEL_PEDESTRIAN) {
            return load_locked(fb == MAIX_AI_MODEL_FACE ? "face" : "person", MAIX_TINYML_TASK_DETECT);
        }
        snprintf(s_tml.error, sizeof(s_tml.error), "Model not found: %s", spec);
        ESP_LOGW(TAG, "%s", s_tml.error);
        return false;
    }

    char model_file[160] = {0};
    maix_tinyml_task_t mud_task = MAIX_TINYML_TASK_AUTO;

    if (has_suffix_ci(resolved, ".mud")) {
        maix_mud_info_t mud;
        if (!maix_ai_parse_mud(resolved, &mud) || !mud.model_path[0]) {
            snprintf(s_tml.error, sizeof(s_tml.error), "Invalid .mud manifest");
            return false;
        }
        snprintf(model_file, sizeof(model_file), "%s", mud.model_path);
        snprintf(s_tml.name, sizeof(s_tml.name), "%s", mud.name);
        if (mud.has_norm) {
            memcpy(s_tml.mean, mud.mean, sizeof(s_tml.mean));
            memcpy(s_tml.scale, mud.scale, sizeof(s_tml.scale));
            s_tml.has_norm = true;
        }
        s_tml.bgr = mud.bgr;
        mud_task = mud.task;
        if (mud.labels_file[0] && file_exists(mud.labels_file)) {
            load_labels_from_file(mud.labels_file);
        } else if (mud.labels_raw[0]) {
            load_labels_from_csv(mud.labels_raw);
        }
    } else {
        snprintf(model_file, sizeof(model_file), "%s", resolved);
        snprintf(s_tml.name, sizeof(s_tml.name), "%s", basename_ptr(resolved));
    }

    if (!file_exists(model_file)) {
        snprintf(s_tml.error, sizeof(s_tml.error), "Missing weights: %s", basename_ptr(model_file));
        ESP_LOGW(TAG, "%s", s_tml.error);
        return false;
    }
    if (s_labels.empty()) {
        try_load_sidecar_labels(model_file);
    }
    snprintf(s_tml.path, sizeof(s_tml.path), "%s", model_file);

    if (has_suffix_ci(model_file, ".espdl")) {
        ESP_LOGI(TAG, "Loading custom ESP-DL model: %s", model_file);
        dl::Model *m = new dl::Model(model_file, fbs::MODEL_LOCATION_IN_SDCARD);
        if (!m || m->get_inputs().empty() || m->get_outputs().empty()) {
            delete m;
            snprintf(s_tml.error, sizeof(s_tml.error), "ESP-DL load failed: %s", basename_ptr(model_file));
            ESP_LOGE(TAG, "%s", s_tml.error);
            return false;
        }
        m->minimize();
        s_tml.espdl_model = m;
        s_tml.backend = MAIX_TINYML_BACKEND_ESPDL;
        s_tml.input_count = (int)m->get_inputs().size();
        s_tml.output_count = (int)m->get_outputs().size();
        std::string in_name, out_name;
        dl::TensorBase *in0 = espdl_get_tensor_by_idx(m->get_inputs(), 0, &in_name);
        dl::TensorBase *out0 = espdl_get_tensor_by_idx(m->get_outputs(), 0, &out_name);
        espdl_fill_tensor_info(in0, in_name, &s_tml.input);
        espdl_fill_tensor_info(out0, out_name, &s_tml.output);

        /* Auto-detect Espressif multi-head YOLO11 / YOLO11-Pose / YOLO11-Seg / YOLO26 .espdl models */
        bool has_y11 = (m->get_output("box0") && m->get_output("score0") &&
                        m->get_output("box1") && m->get_output("score1") &&
                        m->get_output("box2") && m->get_output("score2"));
        bool has_y11_pose = has_y11 && (m->get_output("kpt0") && m->get_output("kpt1") && m->get_output("kpt2"));
        bool has_y26 = (m->get_output("one2one_p3_box") && m->get_output("one2one_p4_box") && m->get_output("one2one_p5_box") &&
                        m->get_output("one2one_p3_cls") && m->get_output("one2one_p4_cls") && m->get_output("one2one_p5_cls"));

        if (has_y11_pose || has_y11 || has_y26) {
            s_tml.espdl_preproc = new dl::image::ImagePreprocessor(m, {0, 0, 0}, {255, 255, 255});
            s_tml.espdl_preproc->enable_letterbox({114, 114, 114});
            if (has_y11_pose) {
                s_tml.espdl_yolo = ESPDL_YOLO11_POSE;
                s_tml.espdl_post = new dl::detect::yolo11posePostProcessor(
                    m, s_tml.espdl_preproc, 0.25f, 0.65f, 10, {{8, 8, 4, 4}, {16, 16, 8, 8}, {32, 32, 16, 16}});
                if (s_labels.empty()) s_labels.emplace_back("person");
            } else if (has_y11) {
                s_tml.espdl_yolo = ESPDL_YOLO11_DETECT;
                s_tml.espdl_post = new dl::detect::yolo11PostProcessor(
                    m, s_tml.espdl_preproc, 0.25f, 0.65f, 10, {{8, 8, 4, 4}, {16, 16, 8, 8}, {32, 32, 16, 16}});
                dl::TensorBase *sc0 = m->get_output("score0");
                if (s_labels.empty() && sc0 && sc0->shape.size() >= 4 && sc0->shape[3] == 80) {
                    load_default_coco80_labels();
                }
            } else {
                s_tml.espdl_yolo = ESPDL_YOLO26_DETECT;
                dl::TensorBase *c3 = m->get_output("one2one_p3_cls");
                if (s_labels.empty() && c3 && c3->shape.size() >= 4) {
                    if (c3->shape[3] == 80) load_default_coco80_labels();
                    else if (c3->shape[3] == 1) s_labels.emplace_back("obj");
                }
            }
            mud_task = MAIX_TINYML_TASK_DETECT;
            ESP_LOGI(TAG, "Detected native ESP-DL multi-head YOLO mode=%d", (int)s_tml.espdl_yolo);
        }
    } else if (has_suffix_ci(model_file, ".tflite")) {
        ESP_LOGI(TAG, "Loading custom TFLite Micro model: %s", model_file);
        char err[96] = {0};
        maix_tflm_ctx_t *ctx = maix_tflm_load(model_file, err, sizeof(err));
        if (!ctx) {
            snprintf(s_tml.error, sizeof(s_tml.error), "%s", err[0] ? err : "TFLite load failed");
            ESP_LOGE(TAG, "%s", s_tml.error);
            return false;
        }
        s_tml.tflm_ctx = ctx;
        s_tml.backend = MAIX_TINYML_BACKEND_TFLM;
        s_tml.input_count = maix_tflm_input_count(ctx);
        s_tml.output_count = maix_tflm_output_count(ctx);
        maix_tflm_tensor_info(ctx, false, 0, &s_tml.input);
        maix_tflm_tensor_info(ctx, true, 0, &s_tml.output);
    } else {
        snprintf(s_tml.error, sizeof(s_tml.error), "Unsupported format: %s", basename_ptr(model_file));
        return false;
    }

    if (task_hint != MAIX_TINYML_TASK_AUTO) s_tml.task = task_hint;
    else if (mud_task != MAIX_TINYML_TASK_AUTO) s_tml.task = mud_task;
    else s_tml.task = infer_task_from_tensors(s_tml.output, s_tml.output_count);

    s_tml.loaded = true;
    s_tml.error[0] = '\0';
    ESP_LOGI(TAG, "TinyML ready [%s/%s] %s in=[%d,%d,%d,%d](%s) out=[%d,%d,%d,%d](%s) labels=%u",
             maix_tinyml_backend_name(s_tml.backend), maix_tinyml_task_name(s_tml.task), s_tml.name,
             s_tml.input.dims[0], s_tml.input.dims[1], s_tml.input.dims[2], s_tml.input.dims[3],
             maix_tensor_dtype_name(s_tml.input.dtype),
             s_tml.output.dims[0], s_tml.output.dims[1], s_tml.output.dims[2], s_tml.output.dims[3],
             maix_tensor_dtype_name(s_tml.output.dtype),
             (unsigned)s_labels.size());
    return true;
}

extern "C" bool maix_tinyml_load(const char *spec, maix_tinyml_task_t task_hint)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    bool ok = load_locked(spec, task_hint);
    xSemaphoreGive(s_ai_lock);
    return ok;
}

extern "C" void maix_tinyml_unload(void)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    unload_locked();
    xSemaphoreGive(s_ai_lock);
}

extern "C" void maix_tinyml_get_status(maix_tinyml_status_t *out)
{
    if (!out) return;
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    memset(out, 0, sizeof(*out));
    out->loaded = s_tml.loaded;
    snprintf(out->name, sizeof(out->name), "%s", s_tml.name);
    snprintf(out->path, sizeof(out->path), "%s", s_tml.path);
    out->backend = s_tml.backend;
    out->task = s_tml.task;
    out->input_count = s_tml.input_count;
    out->output_count = s_tml.output_count;
    out->input = s_tml.input;
    out->output = s_tml.output;
    out->num_labels = (int)s_labels.size();
    out->last_ms = s_tml.last_ms;
    snprintf(out->error, sizeof(out->error), "%s", s_tml.error);
    xSemaphoreGive(s_ai_lock);
}

extern "C" void maix_tinyml_set_norm(const float mean[3], const float scale[3], bool bgr)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    if (mean && scale) {
        memcpy(s_tml.mean, mean, sizeof(s_tml.mean));
        memcpy(s_tml.scale, scale, sizeof(s_tml.scale));
        s_tml.has_norm = true;
    } else {
        s_tml.has_norm = false;
    }
    s_tml.bgr = bgr;
    xSemaphoreGive(s_ai_lock);
}

extern "C" void maix_tinyml_set_task(maix_tinyml_task_t task)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    if (task != MAIX_TINYML_TASK_AUTO) s_tml.task = task;
    xSemaphoreGive(s_ai_lock);
}

static const char *label_locked(int class_id, char *fallback_buf, size_t cap)
{
    if (class_id >= 0 && (size_t)class_id < s_labels.size()) {
        return s_labels[(size_t)class_id].c_str();
    }
    snprintf(fallback_buf, cap, "cls_%d", class_id);
    return fallback_buf;
}

extern "C" const char *maix_tinyml_label(int class_id)
{
    static char s_fb[24];
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    const char *r = label_locked(class_id, s_fb, sizeof(s_fb));
    xSemaphoreGive(s_ai_lock);
    return r;
}

/* ==================== Core Invoke & Post-Processing ==================== */

static bool invoke_current_locked(const float *in_vals, int in_len,
                                  const uint16_t *rgb565, int w, int h,
                                  float *out_ms)
{
    if (!s_tml.loaded) return false;
    float ms = 0.0f;

    if (s_tml.backend == MAIX_TINYML_BACKEND_ESPDL && s_tml.espdl_model) {
        dl::TensorBase *in0 = espdl_get_tensor_by_idx(s_tml.espdl_model->get_inputs(), 0, nullptr);
        if (!in0) return false;
        bool ok = in_vals
            ? espdl_set_input_f32(in0, in_vals, in_len)
            : espdl_set_input_rgb565(in0, rgb565, w, h, s_tml.mean, s_tml.scale, s_tml.has_norm, s_tml.bgr);
        if (!ok) return false;
        int64_t t0 = esp_timer_get_time();
        s_tml.espdl_model->run(dl::RUNTIME_MODE_SINGLE_CORE);
        ms = (float)(esp_timer_get_time() - t0) / 1000.0f;
        s_tml.last_ms = ms;
        if (out_ms) *out_ms = ms;
        return true;
    }

    if (s_tml.backend == MAIX_TINYML_BACKEND_TFLM && s_tml.tflm_ctx) {
        bool ok = in_vals
            ? maix_tflm_set_input_f32(s_tml.tflm_ctx, 0, in_vals, in_len)
            : maix_tflm_set_input_rgb565(s_tml.tflm_ctx, 0, rgb565, w, h,
                                         s_tml.mean, s_tml.scale, s_tml.has_norm, s_tml.bgr);
        if (!ok) return false;
        if (!maix_tflm_invoke(s_tml.tflm_ctx, &ms)) return false;
        s_tml.last_ms = ms;
        if (out_ms) *out_ms = ms;
        return true;
    }

    return false;
}

static int read_output_locked(int out_idx, float *dst, int max_count)
{
    if (s_tml.backend == MAIX_TINYML_BACKEND_ESPDL && s_tml.espdl_model) {
        dl::TensorBase *t = espdl_get_tensor_by_idx(s_tml.espdl_model->get_outputs(), out_idx, nullptr);
        return espdl_get_output_f32(t, dst, max_count);
    }
    if (s_tml.backend == MAIX_TINYML_BACKEND_TFLM && s_tml.tflm_ctx) {
        return maix_tflm_get_output_f32(s_tml.tflm_ctx, out_idx, dst, max_count);
    }
    return -1;
}

static bool get_output_info_locked(int out_idx, maix_tensor_info_t *info)
{
    if (s_tml.backend == MAIX_TINYML_BACKEND_ESPDL && s_tml.espdl_model) {
        std::string nm;
        dl::TensorBase *t = espdl_get_tensor_by_idx(s_tml.espdl_model->get_outputs(), out_idx, &nm);
        if (!t) return false;
        espdl_fill_tensor_info(t, nm, info);
        return true;
    }
    if (s_tml.backend == MAIX_TINYML_BACKEND_TFLM && s_tml.tflm_ctx) {
        return maix_tflm_tensor_info(s_tml.tflm_ctx, true, out_idx, info);
    }
    return false;
}

static int classify_locked(const uint16_t *rgb565, int w, int h,
                           maix_cls_result_t *out_cls, int max_k, float *out_infer_ms)
{
    if (!s_tml.loaded || !rgb565 || !out_cls || max_k <= 0) return 0;

    if (s_tml.backend == MAIX_TINYML_BACKEND_BUILTIN_FACE ||
        s_tml.backend == MAIX_TINYML_BACKEND_BUILTIN_PED) {
        maix_ai_det_t dets[4];
        int nd = run_builtin_detect_locked(
            s_tml.backend == MAIX_TINYML_BACKEND_BUILTIN_FACE ? MAIX_AI_MODEL_FACE : MAIX_AI_MODEL_PEDESTRIAN,
            rgb565, w, h, 0.35f, dets, 4, out_infer_ms);
        if (nd <= 0) return 0;
        memset(&out_cls[0], 0, sizeof(out_cls[0]));
        out_cls[0].class_id = dets[0].class_id;
        out_cls[0].score = dets[0].score;
        strncpy(out_cls[0].label, dets[0].label, sizeof(out_cls[0].label) - 1);
        return 1;
    }

    if (!invoke_current_locked(nullptr, 0, rgb565, w, h, out_infer_ms)) return 0;

    int numel = s_tml.output.numel;
    if (numel <= 0) return 0;
    float *buf = ensure_out_scratch(numel);
    if (!buf) return 0;
    int n = read_output_locked(0, buf, numel);
    if (n <= 0) return 0;

    /* Check if values are already probabilities in [0,1] summing ~1.0; otherwise softmax */
    float sum = 0.0f, vmin = buf[0], vmax = buf[0];
    for (int i = 0; i < n; i++) {
        if (buf[i] < vmin) vmin = buf[i];
        if (buf[i] > vmax) vmax = buf[i];
        sum += buf[i];
    }
    if (n > 1 && (vmin < -0.01f || vmax > 1.05f || fabsf(sum - 1.0f) > 0.15f)) {
        float esum = 0.0f;
        for (int i = 0; i < n; i++) {
            buf[i] = expf(buf[i] - vmax);
            esum += buf[i];
        }
        if (esum > 1e-9f) {
            for (int i = 0; i < n; i++) buf[i] /= esum;
        }
    } else if (n == 1 && (buf[0] < 0.0f || buf[0] > 1.0f)) {
        buf[0] = sigmoid_f(buf[0]);
    }

    int k = max_k < n ? max_k : n;
    for (int r = 0; r < k; r++) {
        int best = -1;
        float best_v = -1e30f;
        for (int i = 0; i < n; i++) {
            if (buf[i] > best_v) {
                best_v = buf[i];
                best = i;
            }
        }
        if (best < 0) break;
        memset(&out_cls[r], 0, sizeof(out_cls[r]));
        out_cls[r].class_id = best;
        out_cls[r].score = best_v;
        char fb[24];
        strncpy(out_cls[r].label, label_locked(best, fb, sizeof(fb)), sizeof(out_cls[r].label) - 1);
        buf[best] = -1e30f;
    }
    return k;
}

static float box_iou(const maix_ai_det_t &a, const maix_ai_det_t &b)
{
    int x1 = a.x > b.x ? a.x : b.x;
    int y1 = a.y > b.y ? a.y : b.y;
    int x2 = (a.x + a.w) < (b.x + b.w) ? (a.x + a.w) : (b.x + b.w);
    int y2 = (a.y + a.h) < (b.y + b.h) ? (a.y + a.h) : (b.y + b.h);
    int iw = x2 - x1;
    int ih = y2 - y1;
    if (iw <= 0 || ih <= 0) return 0.0f;
    float inter = (float)(iw * ih);
    float uni = (float)(a.w * a.h + b.w * b.h) - inter;
    return uni > 1e-3f ? (inter / uni) : 0.0f;
}

static int apply_nms(std::vector<maix_ai_det_t> &cands, float iou_th, maix_ai_det_t *out, int max_dets)
{
    std::sort(cands.begin(), cands.end(), [](const maix_ai_det_t &a, const maix_ai_det_t &b) {
        return a.score > b.score;
    });
    std::vector<bool> sup(cands.size(), false);
    int kept = 0;
    for (size_t i = 0; i < cands.size() && kept < max_dets; i++) {
        if (sup[i]) continue;
        out[kept++] = cands[i];
        for (size_t j = i + 1; j < cands.size(); j++) {
            if (!sup[j] && cands[i].class_id == cands[j].class_id && box_iou(cands[i], cands[j]) > iou_th) {
                sup[j] = true;
            }
        }
    }
    return kept;
}

template <typename T>
static void decode_yolo26_stage(dl::TensorBase *p_box, dl::TensorBase *p_cls,
                                int stride, float conf_th,
                                int border_left, int border_top,
                                float inv_sx, float inv_sy, int img_w, int img_h,
                                std::vector<maix_ai_det_t> &cands)
{
    if (!p_box || !p_cls || p_cls->shape.size() < 4) return;
    int grid_h = p_cls->shape[1];
    int grid_w = p_cls->shape[2];
    int num_cls = p_cls->shape[3];
    float box_scale = DL_SCALE(p_box->exponent);
    float cls_scale = DL_SCALE(p_cls->exponent);
    T *raw_box = (T *)p_box->data;
    T *raw_cls = (T *)p_cls->data;

    float raw_thr_f = dl::math::inverse_sigmoid(conf_th);
    T cls_thr = (T)std::floor(raw_thr_f / cls_scale);

    for (int gy = 0; gy < grid_h; gy++) {
        for (int gx = 0; gx < grid_w; gx++) {
            int pix = gy * grid_w + gx;
            int coff = pix * num_cls;
            float max_sc = -1.0f;
            int best_c = -1;
            for (int c = 0; c < num_cls; c++) {
                T rv = raw_cls[coff + c];
                if (rv <= cls_thr) continue;
                float sc = dl::math::sigmoid(dl::dequantize(rv, cls_scale));
                if (sc > max_sc) { max_sc = sc; best_c = c; }
            }
            if (max_sc < conf_th || best_c < 0) continue;

            int boff = pix * 4;
            float dl_v = dl::dequantize(raw_box[boff + 0], box_scale);
            float dt_v = dl::dequantize(raw_box[boff + 1], box_scale);
            float dr_v = dl::dequantize(raw_box[boff + 2], box_scale);
            float db_v = dl::dequantize(raw_box[boff + 3], box_scale);

            float cx = (float)gx + 0.5f;
            float cy = (float)gy + 0.5f;
            int x1 = clamp_i((int)lrintf((((cx - dl_v) * stride) - border_left) * inv_sx), 0, img_w - 1);
            int y1 = clamp_i((int)lrintf((((cy - dt_v) * stride) - border_top) * inv_sy), 0, img_h - 1);
            int x2 = clamp_i((int)lrintf((((cx + dr_v) * stride) - border_left) * inv_sx), 0, img_w - 1);
            int y2 = clamp_i((int)lrintf((((cy + db_v) * stride) - border_top) * inv_sy), 0, img_h - 1);
            if (x2 - x1 < 2 || y2 - y1 < 2) continue;

            maix_ai_det_t d;
            memset(&d, 0, sizeof(d));
            d.x = x1; d.y = y1; d.w = x2 - x1; d.h = y2 - y1;
            d.class_id = best_c;
            d.score = max_sc;
            char fb[24];
            strncpy(d.label, label_locked(best_c, fb, sizeof(fb)), sizeof(d.label) - 1);
            cands.push_back(d);
            if (cands.size() >= 64) return;
        }
    }
}

static int detect_locked(const uint16_t *rgb565, int w, int h,
                         float conf_th, float iou_th,
                         maix_ai_det_t *out_dets, int max_dets, float *out_infer_ms)
{
    if (!s_tml.loaded || !rgb565 || !out_dets || max_dets <= 0) return 0;

    if (s_tml.backend == MAIX_TINYML_BACKEND_BUILTIN_FACE) {
        int n = run_builtin_detect_locked(MAIX_AI_MODEL_FACE, rgb565, w, h, conf_th, out_dets, max_dets, out_infer_ms);
        if (out_infer_ms) s_tml.last_ms = *out_infer_ms;
        return n;
    }
    if (s_tml.backend == MAIX_TINYML_BACKEND_BUILTIN_PED) {
        int n = run_builtin_detect_locked(MAIX_AI_MODEL_PEDESTRIAN, rgb565, w, h, conf_th, out_dets, max_dets, out_infer_ms);
        if (out_infer_ms) s_tml.last_ms = *out_infer_ms;
        return n;
    }

    /* Native ESP-DL multi-head YOLO11 / YOLO11-Pose / YOLO11-Seg / YOLO26 path */
    if (s_tml.backend == MAIX_TINYML_BACKEND_ESPDL &&
        s_tml.espdl_yolo != ESPDL_YOLO_NONE &&
        s_tml.espdl_model && s_tml.espdl_preproc) {
        dl::image::img_t img;
        img.data = (void *)rgb565;
        img.width = (uint16_t)w;
        img.height = (uint16_t)h;
        img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;

        int64_t t0 = esp_timer_get_time();
        s_tml.espdl_preproc->preprocess(img);
        s_tml.espdl_model->run(dl::RUNTIME_MODE_SINGLE_CORE);

        int count = 0;
        if ((s_tml.espdl_yolo == ESPDL_YOLO11_DETECT || s_tml.espdl_yolo == ESPDL_YOLO11_POSE) && s_tml.espdl_post) {
            s_tml.espdl_post->clear_result();
            s_tml.espdl_post->set_score_thr(conf_th);
            s_tml.espdl_post->set_nms_thr(iou_th > 0.05f ? iou_th : 0.65f);
            s_tml.espdl_post->postprocess();
            auto &res = s_tml.espdl_post->get_result(w, h);
            for (const auto &r : res) {
                if (count >= max_dets) break;
                if (r.box.size() < 4) continue;
                int x1 = clamp_i(r.box[0], 0, w - 1);
                int y1 = clamp_i(r.box[1], 0, h - 1);
                int x2 = clamp_i(r.box[2], 0, w - 1);
                int y2 = clamp_i(r.box[3], 0, h - 1);
                if (x2 - x1 < 2 || y2 - y1 < 2) continue;
                maix_ai_det_t &d = out_dets[count++];
                memset(&d, 0, sizeof(d));
                d.x = x1; d.y = y1; d.w = x2 - x1; d.h = y2 - y1;
                d.class_id = r.category;
                d.score = r.score;
                char fb[24];
                strncpy(d.label, label_locked(r.category, fb, sizeof(fb)), sizeof(d.label) - 1);
                int kp_n = (int)r.keypoint.size();
                if (kp_n > 34) kp_n = 34;
                d.num_keypoints = kp_n / 2;
                for (int i = 0; i < kp_n; i++) {
                    d.keypoints[i] = r.keypoint[i];
                }
            }
        } else if (s_tml.espdl_yolo == ESPDL_YOLO26_DETECT) {
            dl::TensorBase *boxes[3] = {
                s_tml.espdl_model->get_output("one2one_p3_box"),
                s_tml.espdl_model->get_output("one2one_p4_box"),
                s_tml.espdl_model->get_output("one2one_p5_box"),
            };
            dl::TensorBase *clss[3] = {
                s_tml.espdl_model->get_output("one2one_p3_cls"),
                s_tml.espdl_model->get_output("one2one_p4_cls"),
                s_tml.espdl_model->get_output("one2one_p5_cls"),
            };
            static const int k_strides[3] = {8, 16, 32};
            float inv_sx = s_tml.espdl_preproc->get_resize_scale_x(true);
            float inv_sy = s_tml.espdl_preproc->get_resize_scale_y(true);
            int bl = s_tml.espdl_preproc->get_border_left();
            int bt = s_tml.espdl_preproc->get_border_top();
            std::vector<maix_ai_det_t> cands;
            cands.reserve(32);
            for (int si = 0; si < 3; si++) {
                if (!boxes[si] || !clss[si]) continue;
                if (boxes[si]->dtype == dl::DATA_TYPE_INT8 && clss[si]->dtype == dl::DATA_TYPE_INT8) {
                    decode_yolo26_stage<int8_t>(boxes[si], clss[si], k_strides[si], conf_th, bl, bt, inv_sx, inv_sy, w, h, cands);
                } else if (boxes[si]->dtype == dl::DATA_TYPE_INT16 && clss[si]->dtype == dl::DATA_TYPE_INT16) {
                    decode_yolo26_stage<int16_t>(boxes[si], clss[si], k_strides[si], conf_th, bl, bt, inv_sx, inv_sy, w, h, cands);
                }
            }
            /* YOLO26 is NMS-free (one-to-one head): sort by score and keep top-K */
            std::sort(cands.begin(), cands.end(), [](const maix_ai_det_t &a, const maix_ai_det_t &b) {
                return a.score > b.score;
            });
            for (size_t i = 0; i < cands.size() && count < max_dets; i++) {
                out_dets[count++] = cands[i];
            }
        }

        float ms = (float)(esp_timer_get_time() - t0) / 1000.0f;
        s_tml.last_ms = ms;
        if (out_infer_ms) *out_infer_ms = ms;
        return count;
    }

    if (!invoke_current_locked(nullptr, 0, rgb565, w, h, out_infer_ms)) return 0;

    /* Case 1: TFLite SSD DetectionPostprocess (4 outputs: boxes, classes, scores, count) */
    if (s_tml.output_count >= 4 && s_tml.output.ndims >= 2 && s_tml.output.dims[s_tml.output.ndims - 1] == 4) {
        int max_n = s_tml.output.numel / 4;
        if (max_n > 100) max_n = 100;
        float boxes[400], classes[100], scores[100], cnt_f[4] = {0};
        int nb = read_output_locked(0, boxes, max_n * 4);
        int nc = read_output_locked(1, classes, max_n);
        int ns = read_output_locked(2, scores, max_n);
        read_output_locked(3, cnt_f, 1);
        int n_det = (int)lrintf(cnt_f[0]);
        if (n_det <= 0 || n_det > max_n) n_det = max_n;
        if (nb < n_det * 4) n_det = nb / 4;
        if (nc < n_det) n_det = nc;
        if (ns < n_det) n_det = ns;

        int out_n = 0;
        for (int i = 0; i < n_det && out_n < max_dets; i++) {
            if (scores[i] < conf_th) continue;
            float ymin = boxes[i * 4 + 0];
            float xmin = boxes[i * 4 + 1];
            float ymax = boxes[i * 4 + 2];
            float xmax = boxes[i * 4 + 3];
            int x1 = clamp_i((int)lrintf(xmin * w), 0, w - 1);
            int y1 = clamp_i((int)lrintf(ymin * h), 0, h - 1);
            int x2 = clamp_i((int)lrintf(xmax * w), 0, w - 1);
            int y2 = clamp_i((int)lrintf(ymax * h), 0, h - 1);
            if (x2 <= x1 || y2 <= y1) continue;
            maix_ai_det_t &d = out_dets[out_n++];
            memset(&d, 0, sizeof(d));
            d.x = x1; d.y = y1; d.w = x2 - x1; d.h = y2 - y1;
            d.class_id = (int)lrintf(classes[i]);
            d.score = scores[i];
            char fb[24];
            strncpy(d.label, label_locked(d.class_id, fb, sizeof(fb)), sizeof(d.label) - 1);
        }
        return out_n;
    }

    /* Case 2: YOLO-style 3D output tensor [1, D1, D2] */
    maix_tensor_info_t oi;
    if (!get_output_info_locked(0, &oi) || oi.numel <= 0) return 0;

    if (oi.ndims == 3 && oi.dims[0] == 1 && oi.dims[1] >= 5 && oi.dims[2] >= 5) {
        float *raw = ensure_out_scratch(oi.numel);
        if (!raw) return 0;
        if (read_output_locked(0, raw, oi.numel) < oi.numel) return 0;

        int d1 = oi.dims[1], d2 = oi.dims[2];
        /* YOLOv8/11 transposed: [1, 4+C, N] where N > 4+C (e.g. [1, 84, 2100] or [1, 84, 8400]) */
        bool transposed = (d2 > d1 && d1 <= 128);
        int attrs = transposed ? d1 : d2;
        int n_boxes = transposed ? d2 : d1;
        if (attrs < 5) return 0;

        /* Infer input image W,H for pixel-coordinate boxes */
        float in_w = 1.0f, in_h = 1.0f;
        if (s_tml.input.ndims == 4) {
            if (s_tml.input.dims[3] == 1 || s_tml.input.dims[3] == 3) {
                in_h = (float)s_tml.input.dims[1];
                in_w = (float)s_tml.input.dims[2];
            } else {
                in_h = (float)s_tml.input.dims[2];
                in_w = (float)s_tml.input.dims[3];
            }
        }
        /* Detect whether boxes are normalized [0..1] or input-pixel [0..in_w] */
        float max_coord = 0.0f;
        int sample_n = n_boxes < 64 ? n_boxes : 64;
        for (int i = 0; i < sample_n; i++) {
            float v2 = transposed ? raw[2 * n_boxes + i] : raw[i * attrs + 2];
            float v3 = transposed ? raw[3 * n_boxes + i] : raw[i * attrs + 3];
            if (fabsf(v2) > max_coord) max_coord = fabsf(v2);
            if (fabsf(v3) > max_coord) max_coord = fabsf(v3);
        }
        bool normalized = (max_coord <= 1.5f);
        float sx = normalized ? (float)w : ((float)w / (in_w > 1.0f ? in_w : 1.0f));
        float sy = normalized ? (float)h : ((float)h / (in_h > 1.0f ? in_h : 1.0f));

        /* Decide YOLOv5 (5+C with obj) vs YOLOv8/11 (4+C without obj) using label count if known */
        bool has_obj = false;
        if (!s_labels.empty() && attrs == (int)s_labels.size() + 5) has_obj = true;
        else if (attrs == 85) has_obj = true;

        int cls_off = has_obj ? 5 : 4;
        int n_cls = attrs - cls_off;
        if (n_cls <= 0) return 0;

        std::vector<maix_ai_det_t> cands;
        cands.reserve(32);

        for (int i = 0; i < n_boxes; i++) {
            auto at = [&](int a) -> float {
                return transposed ? raw[a * n_boxes + i] : raw[i * attrs + a];
            };
            float obj = has_obj ? at(4) : 1.0f;
            if (has_obj && (obj < 0.0f || obj > 1.0f)) obj = sigmoid_f(obj);
            if (has_obj && obj < conf_th) continue;

            int best_c = 0;
            float best_s = at(cls_off);
            for (int c = 1; c < n_cls; c++) {
                float sc = at(cls_off + c);
                if (sc > best_s) { best_s = sc; best_c = c; }
            }
            if (best_s < 0.0f || best_s > 1.0f) best_s = sigmoid_f(best_s);
            float score = has_obj ? (obj * best_s) : best_s;
            if (score < conf_th) continue;

            float cx = at(0) * sx;
            float cy = at(1) * sy;
            float bw = at(2) * sx;
            float bh = at(3) * sy;
            int x1 = clamp_i((int)lrintf(cx - bw * 0.5f), 0, w - 1);
            int y1 = clamp_i((int)lrintf(cy - bh * 0.5f), 0, h - 1);
            int x2 = clamp_i((int)lrintf(cx + bw * 0.5f), 0, w - 1);
            int y2 = clamp_i((int)lrintf(cy + bh * 0.5f), 0, h - 1);
            if (x2 - x1 < 2 || y2 - y1 < 2) continue;

            maix_ai_det_t d;
            memset(&d, 0, sizeof(d));
            d.x = x1; d.y = y1; d.w = x2 - x1; d.h = y2 - y1;
            d.class_id = best_c;
            d.score = score;
            char fb[24];
            strncpy(d.label, label_locked(best_c, fb, sizeof(fb)), sizeof(d.label) - 1);
            cands.push_back(d);
            if (cands.size() >= 128) break;
        }
        return apply_nms(cands, iou_th > 0.05f ? iou_th : 0.45f, out_dets, max_dets);
    }

    return 0;
}

extern "C" int maix_tinyml_classify(const uint16_t *rgb565, int w, int h,
                                    maix_cls_result_t *out_cls, int max_k,
                                    float *out_infer_ms)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    int n = classify_locked(rgb565, w, h, out_cls, max_k, out_infer_ms);
    xSemaphoreGive(s_ai_lock);
    return n;
}

extern "C" int maix_tinyml_detect(const uint16_t *rgb565, int w, int h,
                                  float conf_th, float iou_th,
                                  maix_ai_det_t *out_dets, int max_dets,
                                  float *out_infer_ms)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    int n = detect_locked(rgb565, w, h, conf_th, iou_th, out_dets, max_dets, out_infer_ms);
    xSemaphoreGive(s_ai_lock);
    return n;
}

extern "C" int maix_tinyml_infer_raw(const float *in_vals, int in_len,
                                     const uint16_t *rgb565, int w, int h,
                                     int out_idx, float *out_vals, int max_out,
                                     float *out_infer_ms)
{
    if (!out_vals || max_out <= 0) return -1;
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    int n = -1;
    if (invoke_current_locked(in_vals, in_len, rgb565, w, h, out_infer_ms)) {
        n = read_output_locked(out_idx, out_vals, max_out);
    }
    xSemaphoreGive(s_ai_lock);
    return n;
}

extern "C" int maix_tinyml_detect_spec(const char *spec, const uint16_t *rgb565, int w, int h,
                                       float conf_th, float iou_th,
                                       maix_ai_det_t *out_dets, int max_dets,
                                       float *out_infer_ms)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    int n = 0;
    if (load_locked(spec, MAIX_TINYML_TASK_DETECT)) {
        n = detect_locked(rgb565, w, h, conf_th, iou_th, out_dets, max_dets, out_infer_ms);
    }
    xSemaphoreGive(s_ai_lock);
    return n;
}

extern "C" int maix_tinyml_classify_spec(const char *spec, const uint16_t *rgb565, int w, int h,
                                         maix_cls_result_t *out_cls, int max_k,
                                         float *out_infer_ms)
{
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);
    int n = 0;
    if (load_locked(spec, MAIX_TINYML_TASK_CLASSIFY)) {
        n = classify_locked(rgb565, w, h, out_cls, max_k, out_infer_ms);
    }
    xSemaphoreGive(s_ai_lock);
    return n;
}

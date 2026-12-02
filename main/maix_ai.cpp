#include "maix_ai.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "human_face_detect.hpp"
#include "pedestrian_detect.hpp"

static const char *TAG = "maix_ai";

static SemaphoreHandle_t s_ai_lock = NULL;
static HumanFaceDetect *s_face_det = nullptr;
static PedestrianDetect *s_ped_det = nullptr;

static void ensure_lock(void)
{
    if (!s_ai_lock) {
        s_ai_lock = xSemaphoreCreateMutex();
    }
}

extern "C" int maix_ai_detect(maix_ai_model_t model, const uint16_t *rgb565, int w, int h,
                              float conf_th, maix_ai_det_t *out_dets, int max_dets,
                              float *out_infer_ms)
{
    if (!rgb565 || !out_dets || max_dets <= 0 || w <= 0 || h <= 0) return 0;
    ensure_lock();
    xSemaphoreTake(s_ai_lock, portMAX_DELAY);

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
            int x1 = r.box[0] < 0 ? 0 : r.box[0];
            int y1 = r.box[1] < 0 ? 0 : r.box[1];
            int x2 = r.box[2] >= w ? w - 1 : r.box[2];
            int y2 = r.box[3] >= h ? h - 1 : r.box[3];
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
            int x1 = r.box[0] < 0 ? 0 : r.box[0];
            int y1 = r.box[1] < 0 ? 0 : r.box[1];
            int x2 = r.box[2] >= w ? w - 1 : r.box[2];
            int y2 = r.box[3] >= h ? h - 1 : r.box[3];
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

    xSemaphoreGive(s_ai_lock);
    return count;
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

extern "C" bool maix_ai_parse_mud(const char *mud_path, maix_mud_info_t *out)
{
    if (!mud_path || !out) return false;
    memset(out, 0, sizeof(*out));
    FILE *f = fopen(mud_path, "r");
    if (!f) return false;

    char line[192];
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
        if (strcmp(k, "model_type") == 0) strncpy(out->model_type, v, sizeof(out->model_type) - 1);
        else if (strcmp(k, "labels") == 0) strncpy(out->labels, v, sizeof(out->labels) - 1);
        else if (strcmp(k, "p4") == 0 || strcmp(k, "espdl") == 0 || strcmp(k, "cvimodel") == 0 || strcmp(k, "axmodel") == 0) {
            strncpy(out->model_path, v, sizeof(out->model_path) - 1);
        }
    }
    fclose(f);
    const char *base = strrchr(mud_path, '/');
    strncpy(out->name, base ? base + 1 : mud_path, sizeof(out->name) - 1);
    out->valid = true;
    return true;
}

extern "C" maix_ai_model_t maix_ai_resolve_model(const char *model_spec)
{
    if (!model_spec || !model_spec[0]) return MAIX_AI_MODEL_FACE;
    maix_mud_info_t mud;
    if (strstr(model_spec, ".mud") && maix_ai_parse_mud(model_spec, &mud)) {
        if (strstr(mud.model_type, "yolo") || strstr(mud.labels, "person")) {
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

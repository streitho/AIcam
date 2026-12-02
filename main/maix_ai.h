#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MAIX_AI_MODEL_FACE = 0,       /* ESP-DL HumanFaceDetect (MSRMNP + 5 keypoints) */
    MAIX_AI_MODEL_PEDESTRIAN = 1, /* ESP-DL PedestrianDetect (PICO_S8_V1) */
} maix_ai_model_t;

typedef struct {
    int x, y, w, h;
    int class_id;
    float score;
    char label[24];
    int num_keypoints;
    int keypoints[10]; /* x0,y0, x1,y1, ... */
} maix_ai_det_t;

typedef struct {
    char name[48];
    char model_type[24];
    char model_path[96];
    char labels[128];
    bool valid;
} maix_mud_info_t;

/* Run on-device ESP-DL INT8 PIE-SIMD inference on an RGB565LE frame.
 * Returns number of detections written to out_dets. */
int maix_ai_detect(maix_ai_model_t model, const uint16_t *rgb565, int w, int h,
                   float conf_th, maix_ai_det_t *out_dets, int max_dets,
                   float *out_infer_ms);

/* Parse a MaixCAM 2 `.mud` INI manifest file from SD/SPIFFS */
bool maix_ai_parse_mud(const char *mud_path, maix_mud_info_t *out);

/* Resolve a model string ("face", "retinaface", "person", "pedestrian", "yolo11", or "*.mud")
 * to the best matching on-device ESP-DL engine. */
maix_ai_model_t maix_ai_resolve_model(const char *model_spec);

#ifdef __cplusplus
}
#endif

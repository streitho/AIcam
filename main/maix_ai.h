#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MAIX_AI_MODEL_FACE = 0,       /* Built-in ESP-DL HumanFaceDetect (MSRMNP + 5 keypoints) */
    MAIX_AI_MODEL_PEDESTRIAN = 1, /* Built-in ESP-DL PedestrianDetect (PICO_S8_V1) */
    MAIX_AI_MODEL_CUSTOM = 2,     /* Dynamically loaded .espdl or .tflite model */
} maix_ai_model_t;

typedef enum {
    MAIX_TINYML_BACKEND_NONE = 0,
    MAIX_TINYML_BACKEND_BUILTIN_FACE,
    MAIX_TINYML_BACKEND_BUILTIN_PED,
    MAIX_TINYML_BACKEND_ESPDL,
    MAIX_TINYML_BACKEND_TFLM,
} maix_tinyml_backend_t;

typedef enum {
    MAIX_TINYML_TASK_AUTO = 0,
    MAIX_TINYML_TASK_CLASSIFY,
    MAIX_TINYML_TASK_DETECT,
    MAIX_TINYML_TASK_RAW,
} maix_tinyml_task_t;

typedef enum {
    MAIX_TENSOR_DTYPE_UNKNOWN = 0,
    MAIX_TENSOR_DTYPE_F32,
    MAIX_TENSOR_DTYPE_I8,
    MAIX_TENSOR_DTYPE_U8,
    MAIX_TENSOR_DTYPE_I16,
    MAIX_TENSOR_DTYPE_I32,
} maix_tensor_dtype_t;

typedef struct {
    int dims[4];
    int ndims;
    int numel;
    maix_tensor_dtype_t dtype;
    float scale;
    int zero_point;
    int exponent;
    char name[32];
} maix_tensor_info_t;

typedef struct {
    int x, y, w, h;
    int class_id;
    float score;
    char label[32];
    int num_keypoints;
    int keypoints[34]; /* Up to 17 COCO pose keypoints (x0,y0 .. x16,y16) or 5 face keypoints */
} maix_ai_det_t;

typedef struct {
    int class_id;
    float score;
    char label[32];
} maix_cls_result_t;

typedef struct {
    char name[48];
    char model_type[24];
    char model_path[128];
    char labels_raw[256];
    char labels_file[128];
    float mean[3];
    float scale[3];
    bool has_norm;
    bool bgr;
    maix_tinyml_task_t task;
    bool valid;
} maix_mud_info_t;

typedef struct {
    char name[48];
    char path[128];
    maix_tinyml_backend_t backend;
    maix_tinyml_task_t task;
    uint32_t size_kb;
} maix_tinyml_entry_t;

typedef struct {
    bool loaded;
    char name[48];
    char path[128];
    maix_tinyml_backend_t backend;
    maix_tinyml_task_t task;
    int input_count;
    int output_count;
    maix_tensor_info_t input;
    maix_tensor_info_t output;
    int num_labels;
    float last_ms;
    char error[96];
} maix_tinyml_status_t;

/* Metadata helpers */
const char *maix_tinyml_backend_name(maix_tinyml_backend_t b);
const char *maix_tinyml_task_name(maix_tinyml_task_t t);
const char *maix_tensor_dtype_name(maix_tensor_dtype_t d);

/* Built-in ESP-DL INT8 PIE-SIMD inference (Face / Pedestrian) */
int maix_ai_detect(maix_ai_model_t model, const uint16_t *rgb565, int w, int h,
                   float conf_th, maix_ai_det_t *out_dets, int max_dets,
                   float *out_infer_ms);

/* Parse a MaixCAM 2 / TinyML `.mud` INI manifest file from SD/SPIFFS */
bool maix_ai_parse_mud(const char *mud_path, maix_mud_info_t *out);

/* Resolve a model string ("face", "person", "*.espdl", "*.tflite", or "*.mud") */
maix_ai_model_t maix_ai_resolve_model(const char *model_spec);

/* Discover built-in + custom (.mud / .espdl / .tflite) models in /sdcard/models and /spiffs */
int maix_tinyml_list_models(maix_tinyml_entry_t *out, int max_entries);

/* Unified custom TinyML lifecycle (loads .espdl via ESP-DL, .tflite via TFLite Micro,
 * .mud manifests, or built-in "face" / "person") */
bool maix_tinyml_load(const char *spec, maix_tinyml_task_t task_hint);
void maix_tinyml_unload(void);
void maix_tinyml_get_status(maix_tinyml_status_t *out);
void maix_tinyml_set_norm(const float mean[3], const float scale[3], bool bgr);
void maix_tinyml_set_task(maix_tinyml_task_t task);
const char *maix_tinyml_label(int class_id);

/* Unified task runners on the currently loaded TinyML model */
int maix_tinyml_classify(const uint16_t *rgb565, int w, int h,
                         maix_cls_result_t *out_cls, int max_k,
                         float *out_infer_ms);

int maix_tinyml_detect(const uint16_t *rgb565, int w, int h,
                       float conf_th, float iou_th,
                       maix_ai_det_t *out_dets, int max_dets,
                       float *out_infer_ms);

/* Generic raw tensor inference:
 * If in_vals != NULL, copies/quantizes in_vals[0..in_len-1] into input(0).
 * If in_vals == NULL and rgb565 != NULL, feeds the resized/normalized image into input(0).
 * Writes dequantized float32 output(out_idx) into out_vals[0..max_out-1].
 * Returns number of output elements written, or -1 on error. */
int maix_tinyml_infer_raw(const float *in_vals, int in_len,
                          const uint16_t *rgb565, int w, int h,
                          int out_idx, float *out_vals, int max_out,
                          float *out_infer_ms);

/* Convenience: load spec if not already active, then run detection/classification */
int maix_tinyml_detect_spec(const char *spec, const uint16_t *rgb565, int w, int h,
                            float conf_th, float iou_th,
                            maix_ai_det_t *out_dets, int max_dets,
                            float *out_infer_ms);

int maix_tinyml_classify_spec(const char *spec, const uint16_t *rgb565, int w, int h,
                              maix_cls_result_t *out_cls, int max_k,
                              float *out_infer_ms);

#ifdef __cplusplus
}
#endif

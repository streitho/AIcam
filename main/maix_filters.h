#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "maix_cv.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Complete MaixCAM 2 (MaixPy v4) + Yahboom K230 (CanMV/OpenMV) real-time filter catalog */
typedef enum {
    MAIX_FLT_NONE = 0,
    MAIX_FLT_XOR_CONTRAST,   /* Neighbor-pixel XOR micro-contrast */
    MAIX_FLT_GAUSSIAN,       /* Gaussian blur (3x3 / 5x5) */
    MAIX_FLT_MEAN,           /* Mean / box blur (3x3 / 5x5) */
    MAIX_FLT_MEDIAN,         /* Median / rank filter (salt-and-pepper removal) */
    MAIX_FLT_MODE,           /* Statistical mode filter (3x3) */
    MAIX_FLT_MIDPOINT,       /* Midpoint (min+max)/2 filter (3x3) */
    MAIX_FLT_BILATERAL,      /* Edge-preserving bilateral filter */
    MAIX_FLT_LAPLACIAN,      /* Laplacian 2nd-derivative edge filter */
    MAIX_FLT_SHARPEN,        /* Unsharp / Laplacian sharpen filter */
    MAIX_FLT_ERODE,          /* Morphological erosion (3x3 min) */
    MAIX_FLT_DILATE,         /* Morphological dilation (3x3 max) */
    MAIX_FLT_MORPH_OPEN,     /* Morphological opening (erode -> dilate) */
    MAIX_FLT_MORPH_CLOSE,    /* Morphological closing (dilate -> erode) */
    MAIX_FLT_HISTEQ,         /* Global luminance histogram equalization */
    MAIX_FLT_CLAHE,          /* Adaptive histogram equalization (CLAHE) */
    MAIX_FLT_GAMMA_CORR,     /* Gamma / contrast / brightness correction */
    MAIX_FLT_NEGATE,         /* Invert / photographic negative */
    MAIX_FLT_BINARY,         /* Otsu adaptive binary threshold */
    MAIX_FLT_CARTOON,        /* Cel-shaded cartoon + bold contour ink */
    MAIX_FLT_CANNY,          /* Canny edge detection (Sobel + NMS + hysteresis) */
    MAIX_FLT_GRAYSCALE,      /* Luminance grayscale */
    MAIX_FLT_RAINBOW,        /* Ironbow / rainbow false-color colormap */
    MAIX_FLT_CHROMINVAR,     /* Chromaticity invariance (shadow removal) */
    MAIX_FLT_ILLUMINVAR,     /* Illumination invariance (log-chromaticity) */
    MAIX_FLT_LENS_CORR,      /* Fisheye / barrel lens distortion correction */
    MAIX_FLT_LINPOLAR,       /* Cartesian -> Linear Polar projection */
    MAIX_FLT_LOGPOLAR,       /* Cartesian -> Log Polar projection */
    MAIX_FLT_COUNT
} maix_filter_id_t;

#define MAIX_FLT_MAX_PARAMS 3

typedef struct {
    const char *name;
    float min_val;
    float max_val;
    float step;
    float def_val;
    bool is_int;
    bool is_bool;
} maix_filter_param_desc_t;

typedef struct {
    bool enabled;
    float params[MAIX_FLT_MAX_PARAMS];
} maix_filter_cfg_t;

typedef struct {
    maix_filter_cfg_t cfg[MAIX_FLT_COUNT];
} maix_filter_pipeline_t;

/* Metadata & lookup */
const char *maix_filter_name(maix_filter_id_t id);
const char *maix_filter_short_name(maix_filter_id_t id);
const char *maix_filter_key(maix_filter_id_t id);
maix_filter_id_t maix_filter_from_key(const char *key);

/* Per-filter parameter schema & formatting */
int maix_filter_param_count(maix_filter_id_t id);
const maix_filter_param_desc_t *maix_filter_param_desc(maix_filter_id_t id, int p_idx);
void maix_filter_format_param(maix_filter_id_t id, int p_idx, float val, char *out, size_t cap);

/* Global pipeline lifecycle (with NVS persistence) + staging edit copy */
void maix_filter_init(void);
void maix_filter_release_hires_scratch(void);
void maix_filter_pipeline_set_defaults(maix_filter_pipeline_t *pipe);
void maix_filter_pipeline_apply(const maix_filter_pipeline_t *pipe, uint16_t *fb, int w, int h);
void maix_filter_apply_active_pipeline(uint16_t *fb, int w, int h);
void maix_filter_apply_one_cfg(maix_filter_id_t id, const maix_filter_cfg_t *cfg, uint16_t *fb, int w, int h);

int  maix_filter_active_count(void);
maix_filter_id_t maix_filter_first_active(void);
void maix_filter_get_active_pipeline(maix_filter_pipeline_t *out);
void maix_filter_set_active_pipeline(const maix_filter_pipeline_t *pipe, bool persist_nvs);
void maix_filter_reset_all(bool persist_nvs);

/* Staging edit pipeline helpers for CV Filters interactive UI */
maix_filter_pipeline_t *maix_filter_edit_begin(void);
maix_filter_pipeline_t *maix_filter_edit_get(void);
int  maix_filter_edit_enabled_count(void);
void maix_filter_edit_commit(void);
void maix_filter_edit_reset_all(void);

/* Apply a single preset filter with default parameters in-place on RGB565 frame */
void maix_filter_apply_preset(maix_filter_id_t id, uint16_t *fb, int w, int h);

/* Individual parameterized MaixCAM 2 / CanMV K230 / OpenMV filter primitives */
void maix_flt_xor_params(uint16_t *fb, int w, int h, float strength, int lim_mul);
void maix_flt_gaussian(uint16_t *fb, int w, int h, int size);
void maix_flt_mean(uint16_t *fb, int w, int h, int size);
void maix_flt_median(uint16_t *fb, int w, int h, int size, float percentile);
void maix_flt_mode(uint16_t *fb, int w, int h, int size);
void maix_flt_mode_bits(uint16_t *fb, int w, int h, int quant_bits);
void maix_flt_midpoint(uint16_t *fb, int w, int h, int size, float bias);
void maix_flt_bilateral(uint16_t *fb, int w, int h, int size, float color_sigma, float space_sigma);
void maix_flt_laplacian(uint16_t *fb, int w, int h, int size, bool sharpen);
void maix_flt_laplacian_gain(uint16_t *fb, int w, int h, float gain, bool sharpen);
void maix_flt_sharpen_amount(uint16_t *fb, int w, int h, float amount);
void maix_flt_morph3x3(uint16_t *fb, int w, int h, const int8_t kernel[9], float mul, int add);
void maix_flt_erode(uint16_t *fb, int w, int h, int size);
void maix_flt_dilate(uint16_t *fb, int w, int h, int size);
void maix_flt_open(uint16_t *fb, int w, int h, int size);
void maix_flt_close(uint16_t *fb, int w, int h, int size);
void maix_flt_histeq(uint16_t *fb, int w, int h, bool adaptive, float clip_limit);
void maix_flt_histeq_mix(uint16_t *fb, int w, int h, bool adaptive, float clip_limit, float mix);
void maix_flt_gamma_corr(uint16_t *fb, int w, int h, float gamma, float contrast, float brightness);
void maix_flt_negate(uint16_t *fb, int w, int h);
void maix_flt_negate_mix(uint16_t *fb, int w, int h, float mix);
void maix_flt_binary_otsu(uint16_t *fb, int w, int h, bool invert);
void maix_flt_binary_otsu_off(uint16_t *fb, int w, int h, int offset, bool invert);
void maix_flt_binary_lab(uint16_t *fb, int w, int h,
                         const maix_lab_thresh_t *thresholds, int num_thresh, bool invert);
void maix_flt_cartoon(uint16_t *fb, int w, int h, int size);
void maix_flt_cartoon_params(uint16_t *fb, int w, int h, int levels, int edge_thr, float smooth_sigma);
void maix_flt_canny(uint16_t *fb, int w, int h, int low_th, int high_th);
void maix_flt_grayscale(uint16_t *fb, int w, int h);
void maix_flt_grayscale_params(uint16_t *fb, int w, int h, int mode, float contrast);
void maix_flt_rainbow(uint16_t *fb, int w, int h);
void maix_flt_rainbow_params(uint16_t *fb, int w, int h, int palette, float gain);
void maix_flt_chrominvar(uint16_t *fb, int w, int h);
void maix_flt_chrominvar_scale(uint16_t *fb, int w, int h, int scale);
void maix_flt_illuminvar(uint16_t *fb, int w, int h);
void maix_flt_illuminvar_params(uint16_t *fb, int w, int h, float alpha, float gain);
void maix_flt_lens_corr(uint16_t *fb, int w, int h, float strength, float zoom);
void maix_flt_linpolar(uint16_t *fb, int w, int h, bool reverse);
void maix_flt_logpolar(uint16_t *fb, int w, int h, bool reverse);

#ifdef __cplusplus
}
#endif

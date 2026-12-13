#include "maix_filters.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

static const char *TAG = "maix_flt";

#define FLT_LO_MAX_PIX (320 * 240)
#define FLT_HI_MAX_PIX (1920 * 1080)
#define FLT_NVS_NS    "maix_flt"
#define FLT_NVS_KEY   "pipe_v1"
#define FLT_NVS_MAGIC 0x4D464C31u /* 'MFL1' */

typedef struct {
    uint32_t magic;
    uint16_t count;
    uint16_t reserved;
    maix_filter_pipeline_t pipe;
} flt_nvs_blob_t;

/* Active scratch pointers (point to permanent lo-res or on-demand hi-res PSRAM buffers) */
static uint16_t *s_tmp1 = NULL;
static uint8_t  *s_gray1 = NULL;
static uint8_t  *s_gray2 = NULL;

static uint16_t *s_lo_tmp1 = NULL;
static uint8_t  *s_lo_gray1 = NULL;
static uint8_t  *s_lo_gray2 = NULL;
static int32_t  *s_warp_lut = NULL;

static uint16_t *s_hi_tmp1 = NULL;
static int       s_hi_tmp1_cap = 0;
static uint8_t  *s_hi_gray1 = NULL;
static int       s_hi_gray1_cap = 0;
static uint8_t  *s_hi_gray2 = NULL;
static int       s_hi_gray2_cap = 0;

static SemaphoreHandle_t s_pipe_lock = NULL;
static SemaphoreHandle_t s_exec_lock = NULL;
static bool s_pipe_inited = false;
static maix_filter_pipeline_t s_active_pipe;
static maix_filter_pipeline_t s_edit_pipe;

typedef enum {
    WARP_NONE = 0,
    WARP_LENS = 1,
    WARP_LINPOLAR = 2,
    WARP_LOGPOLAR = 3,
} warp_kind_t;

static warp_kind_t s_warp_kind = WARP_NONE;
static int   s_warp_w = 0, s_warp_h = 0;
static float s_warp_p1 = 0.0f, s_warp_p2 = 0.0f;
static bool  s_warp_rev = false;

static inline void flt_maybe_yield(int y, int w, int h)
{
    if (w * h > FLT_LO_MAX_PIX && (y & 63) == 63) {
        vTaskDelay(1);
    }
}

static bool ensure_scratch_u16(int n)
{
    if (n <= 0 || n > FLT_HI_MAX_PIX) return false;
    if (n <= FLT_LO_MAX_PIX) {
        if (!s_lo_tmp1) {
            s_lo_tmp1 = (uint16_t *)heap_caps_malloc(FLT_LO_MAX_PIX * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        s_tmp1 = s_lo_tmp1;
        return s_tmp1 != NULL;
    }
    if (s_hi_tmp1 && s_hi_tmp1_cap < n) {
        free(s_hi_tmp1);
        s_hi_tmp1 = NULL;
        s_hi_tmp1_cap = 0;
    }
    if (!s_hi_tmp1) {
        s_hi_tmp1 = (uint16_t *)heap_caps_malloc((size_t)n * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_hi_tmp1) s_hi_tmp1_cap = n;
    }
    s_tmp1 = s_hi_tmp1;
    return s_tmp1 != NULL;
}

static bool ensure_scratch_gray1(int n)
{
    if (n <= 0 || n > FLT_HI_MAX_PIX) return false;
    if (n <= FLT_LO_MAX_PIX) {
        if (!s_lo_gray1) {
            s_lo_gray1 = (uint8_t *)heap_caps_malloc(FLT_LO_MAX_PIX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        s_gray1 = s_lo_gray1;
        return s_gray1 != NULL;
    }
    if (s_hi_gray1 && s_hi_gray1_cap < n) {
        free(s_hi_gray1);
        s_hi_gray1 = NULL;
        s_hi_gray1_cap = 0;
    }
    if (!s_hi_gray1) {
        s_hi_gray1 = (uint8_t *)heap_caps_malloc((size_t)n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_hi_gray1) s_hi_gray1_cap = n;
    }
    s_gray1 = s_hi_gray1;
    return s_gray1 != NULL;
}

static bool ensure_scratch_gray2(int n)
{
    if (n <= 0 || n > FLT_HI_MAX_PIX) return false;
    if (n <= FLT_LO_MAX_PIX) {
        if (!s_lo_gray2) {
            s_lo_gray2 = (uint8_t *)heap_caps_malloc(FLT_LO_MAX_PIX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
        s_gray2 = s_lo_gray2;
        return s_gray2 != NULL;
    }
    if (s_hi_gray2 && s_hi_gray2_cap < n) {
        free(s_hi_gray2);
        s_hi_gray2 = NULL;
        s_hi_gray2_cap = 0;
    }
    if (!s_hi_gray2) {
        s_hi_gray2 = (uint8_t *)heap_caps_malloc((size_t)n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_hi_gray2) s_hi_gray2_cap = n;
    }
    s_gray2 = s_hi_gray2;
    return s_gray2 != NULL;
}

static bool ensure_scratch(int n)
{
    return ensure_scratch_u16(n);
}

static bool ensure_warp_lut(void)
{
    if (!s_warp_lut) {
        s_warp_lut = (int32_t *)heap_caps_malloc(FLT_LO_MAX_PIX * sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    return s_warp_lut != NULL;
}

void maix_filter_release_hires_scratch(void)
{
    if (s_exec_lock) xSemaphoreTake(s_exec_lock, portMAX_DELAY);
    if (s_hi_tmp1) {
        if (s_tmp1 == s_hi_tmp1) s_tmp1 = s_lo_tmp1;
        free(s_hi_tmp1);
        s_hi_tmp1 = NULL;
        s_hi_tmp1_cap = 0;
    }
    if (s_hi_gray1) {
        if (s_gray1 == s_hi_gray1) s_gray1 = s_lo_gray1;
        free(s_hi_gray1);
        s_hi_gray1 = NULL;
        s_hi_gray1_cap = 0;
    }
    if (s_hi_gray2) {
        if (s_gray2 == s_hi_gray2) s_gray2 = s_lo_gray2;
        free(s_hi_gray2);
        s_hi_gray2 = NULL;
        s_hi_gray2_cap = 0;
    }
    if (s_exec_lock) xSemaphoreGive(s_exec_lock);
}

static inline int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline uint16_t pack565(int r8, int g8, int b8)
{
    r8 = clampi(r8, 0, 255);
    g8 = clampi(g8, 0, 255);
    b8 = clampi(b8, 0, 255);
    return (uint16_t)(((r8 & 0xF8) << 8) | ((g8 & 0xFC) << 3) | (b8 >> 3));
}

static inline uint16_t pack565_raw(int r5, int g6, int b5)
{
    r5 = clampi(r5, 0, 31);
    g6 = clampi(g6, 0, 63);
    b5 = clampi(b5, 0, 31);
    return (uint16_t)((r5 << 11) | (g6 << 5) | b5);
}

static inline int p_luma(uint16_t p)
{
    int r = (p >> 8) & 0xF8;
    int g = (p >> 3) & 0xFC;
    int b = (p << 3) & 0xF8;
    return (r * 77 + g * 150 + b * 29) >> 8;
}

typedef struct {
    const char *name;
    const char *short_name;
    const char *key;
    int num_params;
    maix_filter_param_desc_t params[MAIX_FLT_MAX_PARAMS];
} flt_meta_t;

static const flt_meta_t k_flt_meta[MAIX_FLT_COUNT] = {
    [MAIX_FLT_NONE] = {
        "OFF (Raw RGB)", "OFF", "none", 0, {{0}}
    },
    [MAIX_FLT_XOR_CONTRAST] = {
        "XOR Contrast", "XOR", "xor", 2, {
            {"Strength", 0.2f, 2.0f, 0.2f, 1.0f, false, false},
            {"Limit",    1.0f, 5.0f, 1.0f, 3.0f, true,  false},
        }
    },
    [MAIX_FLT_GAUSSIAN] = {
        "Gaussian Blur", "GAUS", "gaussian", 2, {
            {"Kernel", 1.0f, 2.0f, 1.0f, 2.0f, true, false},
            {"Passes", 1.0f, 3.0f, 1.0f, 1.0f, true, false},
        }
    },
    [MAIX_FLT_MEAN] = {
        "Mean / Box Blur", "MEAN", "mean", 2, {
            {"Kernel", 1.0f, 2.0f, 1.0f, 2.0f, true, false},
            {"Passes", 1.0f, 3.0f, 1.0f, 1.0f, true, false},
        }
    },
    [MAIX_FLT_MEDIAN] = {
        "Median Filter", "MED", "median", 2, {
            {"Percent", 0.0f, 1.0f, 0.125f, 0.5f, false, false},
            {"Passes",  1.0f, 2.0f, 1.0f,   1.0f, true,  false},
        }
    },
    [MAIX_FLT_MODE] = {
        "Mode Filter", "MODE", "mode", 2, {
            {"QuantBit", 2.0f, 4.0f, 1.0f, 3.0f, true, false},
            {"Passes",   1.0f, 2.0f, 1.0f, 1.0f, true, false},
        }
    },
    [MAIX_FLT_MIDPOINT] = {
        "Midpoint Filter", "MIDP", "midpoint", 2, {
            {"Bias",   0.0f, 1.0f, 0.1f, 0.5f, false, false},
            {"Passes", 1.0f, 2.0f, 1.0f, 1.0f, true,  false},
        }
    },
    [MAIX_FLT_BILATERAL] = {
        "Bilateral Smooth", "BILA", "bilateral", 2, {
            {"ClrSigma", 0.04f, 0.50f, 0.02f, 0.14f, false, false},
            {"SpcSigma", 0.50f, 3.00f, 0.25f, 1.20f, false, false},
        }
    },
    [MAIX_FLT_LAPLACIAN] = {
        "Laplacian Edge", "LAPL", "laplacian", 2, {
            {"Gain",    1.0f, 4.0f, 0.5f, 2.0f, false, false},
            {"Sharpen", 0.0f, 1.0f, 1.0f, 0.0f, true,  true},
        }
    },
    [MAIX_FLT_SHARPEN] = {
        "Unsharp Sharpen", "SHRP", "sharpen", 1, {
            {"Amount", 0.5f, 3.0f, 0.25f, 1.0f, false, false},
        }
    },
    [MAIX_FLT_ERODE] = {
        "Morph Erode", "EROD", "erode", 1, {
            {"Size", 1.0f, 3.0f, 1.0f, 1.0f, true, false},
        }
    },
    [MAIX_FLT_DILATE] = {
        "Morph Dilate", "DILA", "dilate", 1, {
            {"Size", 1.0f, 3.0f, 1.0f, 1.0f, true, false},
        }
    },
    [MAIX_FLT_MORPH_OPEN] = {
        "Morph Open", "OPEN", "open", 1, {
            {"Size", 1.0f, 3.0f, 1.0f, 1.0f, true, false},
        }
    },
    [MAIX_FLT_MORPH_CLOSE] = {
        "Morph Close", "CLOS", "close", 1, {
            {"Size", 1.0f, 3.0f, 1.0f, 1.0f, true, false},
        }
    },
    [MAIX_FLT_HISTEQ] = {
        "HistEq Contrast", "HEQ", "histeq", 2, {
            {"ClipLim", 0.0f, 8.0f, 0.5f, 0.0f, false, false},
            {"Mix",     0.2f, 1.0f, 0.2f, 1.0f, false, false},
        }
    },
    [MAIX_FLT_CLAHE] = {
        "CLAHE Adaptive", "CLAH", "clahe", 2, {
            {"ClipLim", 1.0f, 8.0f, 0.5f, 3.0f, false, false},
            {"Mix",     0.2f, 1.0f, 0.2f, 1.0f, false, false},
        }
    },
    [MAIX_FLT_GAMMA_CORR] = {
        "Gamma Correct", "GAMM", "gamma", 3, {
            {"Gamma",    0.30f, 3.00f, 0.10f,  1.45f, false, false},
            {"Contrast", 0.50f, 2.00f, 0.10f,  1.15f, false, false},
            {"Bright",  -0.40f, 0.40f, 0.04f, -0.04f, false, false},
        }
    },
    [MAIX_FLT_NEGATE] = {
        "Negate / Invert", "NEG", "negate", 1, {
            {"Mix", 0.2f, 1.0f, 0.2f, 1.0f, false, false},
        }
    },
    [MAIX_FLT_BINARY] = {
        "Binary (Otsu)", "BIN", "binary", 2, {
            {"Offset", -60.0f, 60.0f, 10.0f, 0.0f, true, false},
            {"Invert",   0.0f,  1.0f,  1.0f, 0.0f, true, true},
        }
    },
    [MAIX_FLT_CARTOON] = {
        "Cartoon Cel", "TOON", "cartoon", 3, {
            {"Levels",   3.0f,  10.0f,  1.0f,   6.0f, true,  false},
            {"EdgeThr", 60.0f, 240.0f, 20.0f, 140.0f, true,  false},
            {"Smooth",   0.10f, 0.40f,  0.04f,  0.22f, false, false},
        }
    },
    [MAIX_FLT_CANNY] = {
        "Canny Edges", "CANY", "canny", 2, {
            {"LowThr",  15.0f, 120.0f, 10.0f,  50.0f, true, false},
            {"HighThr", 40.0f, 240.0f, 15.0f, 120.0f, true, false},
        }
    },
    [MAIX_FLT_GRAYSCALE] = {
        "Grayscale", "GRAY", "grayscale", 2, {
            {"Channel",  0.0f, 3.0f, 1.0f, 0.0f, true,  false},
            {"Contrast", 0.5f, 2.0f, 0.1f, 1.0f, false, false},
        }
    },
    [MAIX_FLT_RAINBOW] = {
        "Rainbow / Thermal", "RAIN", "rainbow", 2, {
            {"Palette", 0.0f, 2.0f, 1.0f, 0.0f, true,  false},
            {"Gain",    0.6f, 2.0f, 0.1f, 1.0f, false, false},
        }
    },
    [MAIX_FLT_CHROMINVAR] = {
        "ChromInvar", "CHRM", "chrominvar", 1, {
            {"Scale", 240.0f, 720.0f, 40.0f, 480.0f, true, false},
        }
    },
    [MAIX_FLT_ILLUMINVAR] = {
        "IllumInvar", "ILLM", "illuminvar", 2, {
            {"Alpha",   0.10f,  0.80f,  0.04f,   0.42f, false, false},
            {"Gain",  120.0f, 320.0f,  20.0f,  220.0f,  true,  false},
        }
    },
    [MAIX_FLT_LENS_CORR] = {
        "Lens Correction", "LENS", "lens_corr", 2, {
            {"Strength", 0.50f, 3.50f, 0.15f, 1.80f, false, false},
            {"Zoom",     0.60f, 1.80f, 0.10f, 1.00f, false, false},
        }
    },
    [MAIX_FLT_LINPOLAR] = {
        "Linear Polar", "LPOL", "linpolar", 1, {
            {"Reverse", 0.0f, 1.0f, 1.0f, 0.0f, true, true},
        }
    },
    [MAIX_FLT_LOGPOLAR] = {
        "Log Polar", "LOGP", "logpolar", 1, {
            {"Reverse", 0.0f, 1.0f, 1.0f, 0.0f, true, true},
        }
    },
};

const char *maix_filter_name(maix_filter_id_t id)
{
    if ((unsigned)id >= MAIX_FLT_COUNT) id = MAIX_FLT_NONE;
    return k_flt_meta[id].name;
}

const char *maix_filter_short_name(maix_filter_id_t id)
{
    if ((unsigned)id >= MAIX_FLT_COUNT) id = MAIX_FLT_NONE;
    return k_flt_meta[id].short_name;
}

const char *maix_filter_key(maix_filter_id_t id)
{
    if ((unsigned)id >= MAIX_FLT_COUNT) id = MAIX_FLT_NONE;
    return k_flt_meta[id].key;
}

maix_filter_id_t maix_filter_from_key(const char *key)
{
    if (!key || !key[0]) return MAIX_FLT_NONE;
    if (strcasecmp(key, "off") == 0 || strcmp(key, "0") == 0) return MAIX_FLT_NONE;
    if (strcasecmp(key, "invert") == 0) return MAIX_FLT_NEGATE;
    if (strcasecmp(key, "ironbow") == 0 || strcasecmp(key, "thermal") == 0) return MAIX_FLT_RAINBOW;
    if (strcasecmp(key, "gamma_corr") == 0) return MAIX_FLT_GAMMA_CORR;
    for (int i = 0; i < MAIX_FLT_COUNT; i++) {
        if (strcasecmp(key, k_flt_meta[i].key) == 0 ||
            strcasecmp(key, k_flt_meta[i].short_name) == 0 ||
            strcasecmp(key, k_flt_meta[i].name) == 0) {
            return (maix_filter_id_t)i;
        }
    }
    char *endp = NULL;
    long idx = strtol(key, &endp, 10);
    if (endp && *endp == '\0' && idx >= 0 && idx < MAIX_FLT_COUNT) {
        return (maix_filter_id_t)idx;
    }
    return MAIX_FLT_NONE;
}

int maix_filter_param_count(maix_filter_id_t id)
{
    if ((unsigned)id >= MAIX_FLT_COUNT) return 0;
    return k_flt_meta[id].num_params;
}

const maix_filter_param_desc_t *maix_filter_param_desc(maix_filter_id_t id, int p_idx)
{
    if ((unsigned)id >= MAIX_FLT_COUNT) return NULL;
    if (p_idx < 0 || p_idx >= k_flt_meta[id].num_params) return NULL;
    return &k_flt_meta[id].params[p_idx];
}

void maix_filter_format_param(maix_filter_id_t id, int p_idx, float val, char *out, size_t cap)
{
    if (!out || cap == 0) return;
    const maix_filter_param_desc_t *d = maix_filter_param_desc(id, p_idx);
    if (!d) {
        out[0] = '\0';
        return;
    }
    if (d->is_bool) {
        snprintf(out, cap, "%s", val >= 0.5f ? "ON" : "OFF");
        return;
    }
    if ((id == MAIX_FLT_GAUSSIAN || id == MAIX_FLT_MEAN) && p_idx == 0) {
        snprintf(out, cap, "%s", (int)(val + 0.5f) >= 2 ? "5x5" : "3x3");
        return;
    }
    if (id == MAIX_FLT_GRAYSCALE && p_idx == 0) {
        static const char *k_ch[4] = {"Luma", "Red", "Green", "Blue"};
        int c = clampi((int)(val + 0.5f), 0, 3);
        snprintf(out, cap, "%s", k_ch[c]);
        return;
    }
    if (id == MAIX_FLT_RAINBOW && p_idx == 0) {
        static const char *k_pal[3] = {"Iron", "Jet", "Hot"};
        int p = clampi((int)(val + 0.5f), 0, 2);
        snprintf(out, cap, "%s", k_pal[p]);
        return;
    }
    if (d->is_int) {
        snprintf(out, cap, "%d", (int)lrintf(val));
    } else {
        snprintf(out, cap, "%.2f", val);
    }
}

void maix_filter_pipeline_set_defaults(maix_filter_pipeline_t *pipe)
{
    if (!pipe) return;
    memset(pipe, 0, sizeof(*pipe));
    for (int i = 0; i < MAIX_FLT_COUNT; i++) {
        pipe->cfg[i].enabled = false;
        for (int p = 0; p < k_flt_meta[i].num_params && p < MAIX_FLT_MAX_PARAMS; p++) {
            pipe->cfg[i].params[p] = k_flt_meta[i].params[p].def_val;
        }
    }
}

static void save_pipeline_nvs(const maix_filter_pipeline_t *pipe)
{
    nvs_handle_t h;
    if (nvs_open(FLT_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    flt_nvs_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = FLT_NVS_MAGIC;
    blob.count = MAIX_FLT_COUNT;
    blob.pipe = *pipe;
    if (nvs_set_blob(h, FLT_NVS_KEY, &blob, sizeof(blob)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static bool load_pipeline_nvs(maix_filter_pipeline_t *pipe)
{
    nvs_handle_t h;
    if (nvs_open(FLT_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    flt_nvs_blob_t blob;
    size_t sz = sizeof(blob);
    bool ok = (nvs_get_blob(h, FLT_NVS_KEY, &blob, &sz) == ESP_OK &&
               sz == sizeof(blob) &&
               blob.magic == FLT_NVS_MAGIC &&
               blob.count == MAIX_FLT_COUNT);
    nvs_close(h);
    if (!ok) return false;
    /* Sanitize parameter ranges */
    for (int i = 1; i < MAIX_FLT_COUNT; i++) {
        for (int p = 0; p < k_flt_meta[i].num_params && p < MAIX_FLT_MAX_PARAMS; p++) {
            const maix_filter_param_desc_t *d = &k_flt_meta[i].params[p];
            float v = blob.pipe.cfg[i].params[p];
            if (isnan(v) || isinf(v)) v = d->def_val;
            blob.pipe.cfg[i].params[p] = clampf(v, d->min_val, d->max_val);
        }
    }
    blob.pipe.cfg[MAIX_FLT_NONE].enabled = false;
    *pipe = blob.pipe;
    return true;
}

void maix_filter_init(void)
{
    if (s_pipe_inited) return;
    s_pipe_lock = xSemaphoreCreateMutex();
    s_exec_lock = xSemaphoreCreateMutex();
    maix_filter_pipeline_set_defaults(&s_active_pipe);
    if (load_pipeline_nvs(&s_active_pipe)) {
        int n = 0;
        for (int i = 1; i < MAIX_FLT_COUNT; i++) if (s_active_pipe.cfg[i].enabled) n++;
        ESP_LOGI(TAG, "Loaded saved filter pipeline from NVS (%d active)", n);
    }
    s_edit_pipe = s_active_pipe;
    s_pipe_inited = true;
}

static void ensure_pipe_init(void)
{
    if (!s_pipe_inited) maix_filter_init();
}

int maix_filter_active_count(void)
{
    ensure_pipe_init();
    int n = 0;
    if (s_pipe_lock) xSemaphoreTake(s_pipe_lock, portMAX_DELAY);
    for (int i = 1; i < MAIX_FLT_COUNT; i++) {
        if (s_active_pipe.cfg[i].enabled) n++;
    }
    if (s_pipe_lock) xSemaphoreGive(s_pipe_lock);
    return n;
}

maix_filter_id_t maix_filter_first_active(void)
{
    ensure_pipe_init();
    maix_filter_id_t found = MAIX_FLT_NONE;
    if (s_pipe_lock) xSemaphoreTake(s_pipe_lock, portMAX_DELAY);
    for (int i = 1; i < MAIX_FLT_COUNT; i++) {
        if (s_active_pipe.cfg[i].enabled) {
            found = (maix_filter_id_t)i;
            break;
        }
    }
    if (s_pipe_lock) xSemaphoreGive(s_pipe_lock);
    return found;
}

void maix_filter_get_active_pipeline(maix_filter_pipeline_t *out)
{
    if (!out) return;
    ensure_pipe_init();
    if (s_pipe_lock) xSemaphoreTake(s_pipe_lock, portMAX_DELAY);
    *out = s_active_pipe;
    if (s_pipe_lock) xSemaphoreGive(s_pipe_lock);
}

void maix_filter_set_active_pipeline(const maix_filter_pipeline_t *pipe, bool persist_nvs)
{
    if (!pipe) return;
    ensure_pipe_init();
    if (s_pipe_lock) xSemaphoreTake(s_pipe_lock, portMAX_DELAY);
    s_active_pipe = *pipe;
    s_active_pipe.cfg[MAIX_FLT_NONE].enabled = false;
    if (s_pipe_lock) xSemaphoreGive(s_pipe_lock);
    if (persist_nvs) save_pipeline_nvs(&s_active_pipe);
}

void maix_filter_reset_all(bool persist_nvs)
{
    ensure_pipe_init();
    maix_filter_pipeline_t def;
    maix_filter_pipeline_set_defaults(&def);
    maix_filter_set_active_pipeline(&def, persist_nvs);
    s_edit_pipe = def;
}

maix_filter_pipeline_t *maix_filter_edit_begin(void)
{
    ensure_pipe_init();
    maix_filter_get_active_pipeline(&s_edit_pipe);
    return &s_edit_pipe;
}

maix_filter_pipeline_t *maix_filter_edit_get(void)
{
    ensure_pipe_init();
    return &s_edit_pipe;
}

int maix_filter_edit_enabled_count(void)
{
    ensure_pipe_init();
    int n = 0;
    for (int i = 1; i < MAIX_FLT_COUNT; i++) {
        if (s_edit_pipe.cfg[i].enabled) n++;
    }
    return n;
}

void maix_filter_edit_commit(void)
{
    ensure_pipe_init();
    maix_filter_set_active_pipeline(&s_edit_pipe, true);
    ESP_LOGI(TAG, "Committed filter pipeline (%d active)", maix_filter_active_count());
}

void maix_filter_edit_reset_all(void)
{
    maix_filter_reset_all(true);
    ESP_LOGI(TAG, "Reset all filters and parameters to defaults");
}

/* ============================================================================
 * 1. Parameterized Neighbor-Pixel XOR Contrast
 * ============================================================================ */
static inline int xor_boost_ch_p(int c, int n, int max_v, int str_q8, int lim_mul)
{
    int x = c ^ n;
    int d = c >= n ? (c - n) : (n - c);
    int lim = d * lim_mul;
    int mag = (x < lim) ? x : lim;
    int boost = (((mag + d) >> 1) * str_q8) >> 8;
    return c >= n ? clampi(c + boost, 0, max_v) : clampi(c - boost, 0, max_v);
}

void maix_flt_xor_params(uint16_t *fb, int w, int h, float strength, int lim_mul)
{
    if (!fb || w < 3 || h < 3 || w > 2048) return;
    int str_q8 = clampi((int)(strength * 256.0f + 0.5f), 32, 640);
    lim_mul = clampi(lim_mul, 1, 6);
    static uint16_t prev_row[2048];
    static uint16_t curr_row[2048];
    memcpy(prev_row, fb, (size_t)w * sizeof(uint16_t));
    memcpy(curr_row, fb + w, (size_t)w * sizeof(uint16_t));

    for (int y = 1; y < h - 1; y++) {
        const uint16_t *next_row = fb + (size_t)(y + 1) * w;
        uint16_t *out = fb + (size_t)y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t c = curr_row[x];
            uint16_t l = curr_row[x - 1], r = curr_row[x + 1];
            uint16_t u = prev_row[x], d = next_row[x];
            int cr = (c >> 11) & 31, cg = (c >> 5) & 63, cb = c & 31;
            int nr = (((l >> 11) & 31) + ((r >> 11) & 31) + ((u >> 11) & 31) + ((d >> 11) & 31) + 2) >> 2;
            int ng = (((l >> 5) & 63)  + ((r >> 5) & 63)  + ((u >> 5) & 63)  + ((d >> 5) & 63)  + 2) >> 2;
            int nb = ((l & 31)         + (r & 31)         + (u & 31)         + (d & 31)         + 2) >> 2;
            out[x] = (uint16_t)((xor_boost_ch_p(cr, nr, 31, str_q8, lim_mul) << 11) |
                                (xor_boost_ch_p(cg, ng, 63, str_q8, lim_mul) << 5) |
                                xor_boost_ch_p(cb, nb, 31, str_q8, lim_mul));
        }
        memcpy(prev_row, curr_row, (size_t)w * sizeof(uint16_t));
        memcpy(curr_row, next_row, (size_t)w * sizeof(uint16_t));
        flt_maybe_yield(y, w, h);
    }
}

/* ============================================================================
 * 2. Separable Gaussian Blur (size=1 -> 3x3 [1,2,1], size>=2 -> 5x5 [1,4,6,4,1])
 * ============================================================================ */
void maix_flt_gaussian(uint16_t *fb, int w, int h, int size)
{
    if (!fb || w < 5 || h < 5 || !ensure_scratch(w * h)) return;
    if (size < 1) size = 1;
    if (size >= 2) {
        for (int y = 0; y < h; y++) {
            const uint16_t *sr = fb + y * w;
            uint16_t *dr = s_tmp1 + y * w;
            for (int x = 0; x < w; x++) {
                uint16_t p0 = sr[clampi(x - 2, 0, w - 1)];
                uint16_t p1 = sr[clampi(x - 1, 0, w - 1)];
                uint16_t p2 = sr[x];
                uint16_t p3 = sr[clampi(x + 1, 0, w - 1)];
                uint16_t p4 = sr[clampi(x + 2, 0, w - 1)];
                int r = (((p0 >> 11) & 31) + 4 * ((p1 >> 11) & 31) + 6 * ((p2 >> 11) & 31) + 4 * ((p3 >> 11) & 31) + ((p4 >> 11) & 31) + 8) >> 4;
                int g = (((p0 >> 5) & 63)  + 4 * ((p1 >> 5) & 63)  + 6 * ((p2 >> 5) & 63)  + 4 * ((p3 >> 5) & 63)  + ((p4 >> 5) & 63)  + 8) >> 4;
                int b = ((p0 & 31)         + 4 * (p1 & 31)         + 6 * (p2 & 31)         + 4 * (p3 & 31)         + (p4 & 31)         + 8) >> 4;
                dr[x] = (uint16_t)((r << 11) | (g << 5) | b);
            }
        }
        for (int y = 0; y < h; y++) {
            const uint16_t *r0 = s_tmp1 + clampi(y - 2, 0, h - 1) * w;
            const uint16_t *r1 = s_tmp1 + clampi(y - 1, 0, h - 1) * w;
            const uint16_t *r2 = s_tmp1 + y * w;
            const uint16_t *r3 = s_tmp1 + clampi(y + 1, 0, h - 1) * w;
            const uint16_t *r4 = s_tmp1 + clampi(y + 2, 0, h - 1) * w;
            uint16_t *dr = fb + y * w;
            for (int x = 0; x < w; x++) {
                uint16_t p0 = r0[x], p1 = r1[x], p2 = r2[x], p3 = r3[x], p4 = r4[x];
                int r = (((p0 >> 11) & 31) + 4 * ((p1 >> 11) & 31) + 6 * ((p2 >> 11) & 31) + 4 * ((p3 >> 11) & 31) + ((p4 >> 11) & 31) + 8) >> 4;
                int g = (((p0 >> 5) & 63)  + 4 * ((p1 >> 5) & 63)  + 6 * ((p2 >> 5) & 63)  + 4 * ((p3 >> 5) & 63)  + ((p4 >> 5) & 63)  + 8) >> 4;
                int b = ((p0 & 31)         + 4 * (p1 & 31)         + 6 * (p2 & 31)         + 4 * (p3 & 31)         + (p4 & 31)         + 8) >> 4;
                dr[x] = (uint16_t)((r << 11) | (g << 5) | b);
            }
        }
        return;
    }

    for (int y = 0; y < h; y++) {
        const uint16_t *sr = fb + y * w;
        uint16_t *dr = s_tmp1 + y * w;
        dr[0] = sr[0];
        dr[w - 1] = sr[w - 1];
        for (int x = 1; x < w - 1; x++) {
            uint16_t a = sr[x - 1], c = sr[x], d = sr[x + 1];
            int r = (((a >> 11) & 31) + (((c >> 11) & 31) << 1) + ((d >> 11) & 31) + 2) >> 2;
            int g = (((a >> 5) & 63)  + (((c >> 5) & 63) << 1)  + ((d >> 5) & 63)  + 2) >> 2;
            int b = ((a & 31)         + ((c & 31) << 1)         + (d & 31)         + 2) >> 2;
            dr[x] = (uint16_t)((r << 11) | (g << 5) | b);
        }
    }
    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *dr = fb + y * w;
        for (int x = 0; x < w; x++) {
            uint16_t a = r0[x], c = r1[x], d = r2[x];
            int r = (((a >> 11) & 31) + (((c >> 11) & 31) << 1) + ((d >> 11) & 31) + 2) >> 2;
            int g = (((a >> 5) & 63)  + (((c >> 5) & 63) << 1)  + ((d >> 5) & 63)  + 2) >> 2;
            int b = ((a & 31)         + ((c & 31) << 1)         + (d & 31)         + 2) >> 2;
            dr[x] = (uint16_t)((r << 11) | (g << 5) | b);
        }
    }
}

/* ============================================================================
 * 3. Separable Mean / Box Filter (size=1 -> 3x3, size>=2 -> 5x5)
 * ============================================================================ */
void maix_flt_mean(uint16_t *fb, int w, int h, int size)
{
    if (!fb || w < 5 || h < 5 || !ensure_scratch(w * h)) return;
    int rad = (size >= 2) ? 2 : 1;
    int win = rad * 2 + 1;
    int inv = (win == 5) ? 52429 : 87382;

    for (int y = 0; y < h; y++) {
        const uint16_t *sr = fb + y * w;
        uint16_t *dr = s_tmp1 + y * w;
        for (int x = 0; x < w; x++) {
            int sr_ = 0, sg = 0, sb = 0;
            for (int k = -rad; k <= rad; k++) {
                uint16_t p = sr[clampi(x + k, 0, w - 1)];
                sr_ += (p >> 11) & 31;
                sg  += (p >> 5) & 63;
                sb  += p & 31;
            }
            dr[x] = (uint16_t)((((sr_ * inv) >> 18) << 11) | (((sg * inv) >> 18) << 5) | ((sb * inv) >> 18));
        }
    }
    for (int y = 0; y < h; y++) {
        uint16_t *dr = fb + y * w;
        for (int x = 0; x < w; x++) {
            int sr_ = 0, sg = 0, sb = 0;
            for (int k = -rad; k <= rad; k++) {
                uint16_t p = s_tmp1[clampi(y + k, 0, h - 1) * w + x];
                sr_ += (p >> 11) & 31;
                sg  += (p >> 5) & 63;
                sb  += p & 31;
            }
            dr[x] = (uint16_t)((((sr_ * inv) >> 18) << 11) | (((sg * inv) >> 18) << 5) | ((sb * inv) >> 18));
        }
    }
}

/* ============================================================================
 * 4. Median / Percentile Filter (fast 9-element sorting network)
 * ============================================================================ */
static inline void sort9_u8(uint8_t a[9])
{
#define SWAP9(i, j) do { if (a[i] > a[j]) { uint8_t t = a[i]; a[i] = a[j]; a[j] = t; } } while (0)
    SWAP9(0, 1); SWAP9(3, 4); SWAP9(6, 7);
    SWAP9(1, 2); SWAP9(4, 5); SWAP9(7, 8);
    SWAP9(0, 1); SWAP9(3, 4); SWAP9(6, 7);
    SWAP9(0, 3); SWAP9(3, 6); SWAP9(0, 3);
    SWAP9(1, 4); SWAP9(4, 7); SWAP9(1, 4);
    SWAP9(2, 5); SWAP9(5, 8); SWAP9(2, 5);
    SWAP9(1, 3); SWAP9(5, 7);
    SWAP9(2, 6); SWAP9(4, 6); SWAP9(2, 4);
    SWAP9(2, 3); SWAP9(5, 6);
    SWAP9(3, 4); SWAP9(4, 5);
#undef SWAP9
}

void maix_flt_median(uint16_t *fb, int w, int h, int size, float percentile)
{
    (void)size;
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
    int rank = clampi((int)(percentile * 8.0f + 0.5f), 0, 8);

    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *out = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t n[9] = {
                r0[x - 1], r0[x], r0[x + 1],
                r1[x - 1], r1[x], r1[x + 1],
                r2[x - 1], r2[x], r2[x + 1],
            };
            uint8_t rv[9], gv[9], bv[9];
            for (int i = 0; i < 9; i++) {
                rv[i] = (uint8_t)((n[i] >> 11) & 31);
                gv[i] = (uint8_t)((n[i] >> 5) & 63);
                bv[i] = (uint8_t)(n[i] & 31);
            }
            sort9_u8(rv);
            sort9_u8(gv);
            sort9_u8(bv);
            out[x] = (uint16_t)((rv[rank] << 11) | (gv[rank] << 5) | bv[rank]);
        }
        flt_maybe_yield(y, w, h);
    }
}

/* ============================================================================
 * 5. Mode Filter (3x3 most frequent quantized color)
 * ============================================================================ */
void maix_flt_mode_bits(uint16_t *fb, int w, int h, int quant_bits)
{
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
    uint16_t mask = 0xE71Cu; /* 3 bits/ch */
    if (quant_bits <= 2) mask = 0xC618u;
    else if (quant_bits >= 4) mask = 0xF79Eu;

    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *out = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t n[9] = {
                r0[x - 1], r0[x], r0[x + 1],
                r1[x - 1], r1[x], r1[x + 1],
                r2[x - 1], r2[x], r2[x + 1],
            };
            uint16_t q[9];
            for (int i = 0; i < 9; i++) q[i] = (uint16_t)(n[i] & mask);
            int best_idx = 4, best_cnt = 1;
            for (int i = 0; i < 9; i++) {
                int c = 1;
                for (int j = i + 1; j < 9; j++) {
                    if (q[j] == q[i]) c++;
                }
                if (c > best_cnt) {
                    best_cnt = c;
                    best_idx = i;
                }
            }
            out[x] = n[best_idx];
        }
        flt_maybe_yield(y, w, h);
    }
}

void maix_flt_mode(uint16_t *fb, int w, int h, int size)
{
    (void)size;
    maix_flt_mode_bits(fb, w, h, 3);
}

/* ============================================================================
 * 6. Midpoint Filter (min*(1-bias) + max*bias)
 * ============================================================================ */
void maix_flt_midpoint(uint16_t *fb, int w, int h, int size, float bias)
{
    (void)size;
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
    int wb = clampi((int)(bias * 256.0f + 0.5f), 0, 256);
    int wa = 256 - wb;

    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *out = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t n[9] = {
                r0[x - 1], r0[x], r0[x + 1],
                r1[x - 1], r1[x], r1[x + 1],
                r2[x - 1], r2[x], r2[x + 1],
            };
            int rmin = 31, rmax = 0, gmin = 63, gmax = 0, bmin = 31, bmax = 0;
            for (int i = 0; i < 9; i++) {
                int r = (n[i] >> 11) & 31;
                int g = (n[i] >> 5) & 63;
                int b = n[i] & 31;
                if (r < rmin) rmin = r;
                if (r > rmax) rmax = r;
                if (g < gmin) gmin = g;
                if (g > gmax) gmax = g;
                if (b < bmin) bmin = b;
                if (b > bmax) bmax = b;
            }
            int ro = (rmin * wa + rmax * wb + 128) >> 8;
            int go = (gmin * wa + gmax * wb + 128) >> 8;
            int bo = (bmin * wa + bmax * wb + 128) >> 8;
            out[x] = (uint16_t)((ro << 11) | (go << 5) | bo);
        }
        flt_maybe_yield(y, w, h);
    }
}

/* ============================================================================
 * 7. Bilateral Filter
 * ============================================================================ */
void maix_flt_bilateral(uint16_t *fb, int w, int h, int size, float color_sigma, float space_sigma)
{
    (void)size;
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));

    if (color_sigma <= 0.005f) color_sigma = 0.12f;
    if (space_sigma <= 0.1f) space_sigma = 1.0f;
    float c_denom = 2.0f * (color_sigma * 125.0f) * (color_sigma * 125.0f);
    if (c_denom < 4.0f) c_denom = 4.0f;
    uint16_t clut[128];
    for (int d = 0; d < 128; d++) {
        float wv = expf(-(float)(d * d) / c_denom);
        clut[d] = (uint16_t)(wv * 255.0f + 0.5f);
    }
    int ws_c = 256;
    int ws_e = (int)(expf(-1.0f / (2.0f * space_sigma * space_sigma)) * 256.0f);
    int ws_d = (int)(expf(-2.0f / (2.0f * space_sigma * space_sigma)) * 256.0f);
    const int sw[9] = {ws_d, ws_e, ws_d, ws_e, ws_c, ws_e, ws_d, ws_e, ws_d};

    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *out = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t c = r1[x];
            int cr = (c >> 11) & 31, cg = (c >> 5) & 63, cb = c & 31;
            uint16_t n[9] = {
                r0[x - 1], r0[x], r0[x + 1],
                r1[x - 1], c,     r1[x + 1],
                r2[x - 1], r2[x], r2[x + 1],
            };
            int sum_r = 0, sum_g = 0, sum_b = 0, sum_w = 0;
            for (int i = 0; i < 9; i++) {
                int nr = (n[i] >> 11) & 31;
                int ng = (n[i] >> 5) & 63;
                int nb = n[i] & 31;
                int dist = abs(nr - cr) + abs(ng - cg) + abs(nb - cb);
                if (dist > 127) dist = 127;
                int wt = (sw[i] * clut[dist]) >> 8;
                sum_r += nr * wt;
                sum_g += ng * wt;
                sum_b += nb * wt;
                sum_w += wt;
            }
            if (sum_w <= 0) sum_w = 1;
            out[x] = pack565_raw(sum_r / sum_w, sum_g / sum_w, sum_b / sum_w);
        }
        flt_maybe_yield(y, w, h);
    }
}

/* ============================================================================
 * 8. 3x3 Morph Convolution, Laplacian & Sharpen
 * ============================================================================ */
void maix_flt_morph3x3(uint16_t *fb, int w, int h, const int8_t kernel[9], float mul, int add)
{
    if (!fb || !kernel || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
    int mul_q8 = (int)(mul * 256.0f + (mul >= 0 ? 0.5f : -0.5f));
    int add_r = add >> 3, add_g = add >> 2, add_b = add >> 3;

    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *out = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t n[9] = {
                r0[x - 1], r0[x], r0[x + 1],
                r1[x - 1], r1[x], r1[x + 1],
                r2[x - 1], r2[x], r2[x + 1],
            };
            int ar = 0, ag = 0, ab = 0;
            for (int i = 0; i < 9; i++) {
                int k = kernel[i];
                if (!k) continue;
                ar += ((n[i] >> 11) & 31) * k;
                ag += ((n[i] >> 5) & 63)  * k;
                ab += (n[i] & 31)         * k;
            }
            int ro = ((ar * mul_q8) >> 8) + add_r;
            int go = ((ag * mul_q8) >> 8) + add_g;
            int bo = ((ab * mul_q8) >> 8) + add_b;
            out[x] = pack565_raw(ro, go, bo);
        }
    }
}

void maix_flt_sharpen_amount(uint16_t *fb, int w, int h, float amount)
{
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
    int amt_q8 = clampi((int)(amount * 256.0f + 0.5f), 32, 1024);
    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *out = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t c = r1[x], u = r0[x], d = r2[x], l = r1[x - 1], ri = r1[x + 1];
            int cr = (c >> 11) & 31, cg = (c >> 5) & 63, cb = c & 31;
            int dr = 4 * cr - ((u >> 11) & 31) - ((d >> 11) & 31) - ((l >> 11) & 31) - ((ri >> 11) & 31);
            int dg = 4 * cg - ((u >> 5) & 63)  - ((d >> 5) & 63)  - ((l >> 5) & 63)  - ((ri >> 5) & 63);
            int db = 4 * cb - (u & 31)         - (d & 31)         - (l & 31)         - (ri & 31);
            out[x] = pack565_raw(cr + ((dr * amt_q8) >> 8),
                                 cg + ((dg * amt_q8) >> 8),
                                 cb + ((db * amt_q8) >> 8));
        }
    }
}

void maix_flt_laplacian_gain(uint16_t *fb, int w, int h, float gain, bool sharpen)
{
    if (sharpen) {
        maix_flt_sharpen_amount(fb, w, h, gain * 0.5f);
        return;
    }
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
    int g_q8 = clampi((int)(gain * 256.0f + 0.5f), 64, 1536);
    for (int y = 1; y < h - 1; y++) {
        const uint16_t *r0 = s_tmp1 + (y - 1) * w;
        const uint16_t *r1 = s_tmp1 + y * w;
        const uint16_t *r2 = s_tmp1 + (y + 1) * w;
        uint16_t *out = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            uint16_t c = r1[x], u = r0[x], d = r2[x], l = r1[x - 1], ri = r1[x + 1];
            int dr = abs(4 * ((c >> 11) & 31) - ((u >> 11) & 31) - ((d >> 11) & 31) - ((l >> 11) & 31) - ((ri >> 11) & 31));
            int dg = abs(4 * ((c >> 5) & 63)  - ((u >> 5) & 63)  - ((d >> 5) & 63)  - ((l >> 5) & 63)  - ((ri >> 5) & 63));
            int db = abs(4 * (c & 31)         - (u & 31)         - (d & 31)         - (l & 31)         - (ri & 31));
            out[x] = pack565_raw((dr * g_q8) >> 8, (dg * g_q8) >> 8, (db * g_q8) >> 8);
        }
    }
}

void maix_flt_laplacian(uint16_t *fb, int w, int h, int size, bool sharpen)
{
    (void)size;
    maix_flt_laplacian_gain(fb, w, h, 2.0f, sharpen);
}

/* ============================================================================
 * 9. Morphological Operations: Erode, Dilate, Open, Close
 * ============================================================================ */
void maix_flt_erode(uint16_t *fb, int w, int h, int size)
{
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    int iters = clampi(size, 1, 3);
    for (int it = 0; it < iters; it++) {
        memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
        for (int y = 1; y < h - 1; y++) {
            const uint16_t *r0 = s_tmp1 + (y - 1) * w;
            const uint16_t *r1 = s_tmp1 + y * w;
            const uint16_t *r2 = s_tmp1 + (y + 1) * w;
            uint16_t *out = fb + y * w;
            for (int x = 1; x < w - 1; x++) {
                uint16_t n[9] = {
                    r0[x - 1], r0[x], r0[x + 1],
                    r1[x - 1], r1[x], r1[x + 1],
                    r2[x - 1], r2[x], r2[x + 1],
                };
                int mr = 31, mg = 63, mb = 31;
                for (int i = 0; i < 9; i++) {
                    int r = (n[i] >> 11) & 31, g = (n[i] >> 5) & 63, b = n[i] & 31;
                    if (r < mr) mr = r;
                    if (g < mg) mg = g;
                    if (b < mb) mb = b;
                }
                out[x] = (uint16_t)((mr << 11) | (mg << 5) | mb);
            }
        }
    }
}

void maix_flt_dilate(uint16_t *fb, int w, int h, int size)
{
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h)) return;
    int iters = clampi(size, 1, 3);
    for (int it = 0; it < iters; it++) {
        memcpy(s_tmp1, fb, (size_t)w * h * sizeof(uint16_t));
        for (int y = 1; y < h - 1; y++) {
            const uint16_t *r0 = s_tmp1 + (y - 1) * w;
            const uint16_t *r1 = s_tmp1 + y * w;
            const uint16_t *r2 = s_tmp1 + (y + 1) * w;
            uint16_t *out = fb + y * w;
            for (int x = 1; x < w - 1; x++) {
                uint16_t n[9] = {
                    r0[x - 1], r0[x], r0[x + 1],
                    r1[x - 1], r1[x], r1[x + 1],
                    r2[x - 1], r2[x], r2[x + 1],
                };
                int mr = 0, mg = 0, mb = 0;
                for (int i = 0; i < 9; i++) {
                    int r = (n[i] >> 11) & 31, g = (n[i] >> 5) & 63, b = n[i] & 31;
                    if (r > mr) mr = r;
                    if (g > mg) mg = g;
                    if (b > mb) mb = b;
                }
                out[x] = (uint16_t)((mr << 11) | (mg << 5) | mb);
            }
        }
    }
}

void maix_flt_open(uint16_t *fb, int w, int h, int size)
{
    maix_flt_erode(fb, w, h, size);
    maix_flt_dilate(fb, w, h, size);
}

void maix_flt_close(uint16_t *fb, int w, int h, int size)
{
    maix_flt_dilate(fb, w, h, size);
    maix_flt_erode(fb, w, h, size);
}

/* ============================================================================
 * 10. Histogram Equalization (Global HistEq & Adaptive 4x4 Tile CLAHE) + Mix
 * ============================================================================ */
static void build_hist_lut(uint32_t hist[256], uint32_t total, float clip_limit, uint8_t lut[256])
{
    if (total == 0) {
        for (int i = 0; i < 256; i++) lut[i] = (uint8_t)i;
        return;
    }
    if (clip_limit > 0.0f) {
        uint32_t limit = (uint32_t)((clip_limit * (float)total) / 256.0f);
        if (limit < 1) limit = 1;
        uint32_t excess = 0;
        for (int i = 0; i < 256; i++) {
            if (hist[i] > limit) {
                excess += hist[i] - limit;
                hist[i] = limit;
            }
        }
        uint32_t add_each = excess / 256;
        for (int i = 0; i < 256; i++) hist[i] += add_each;
    }
    uint32_t cdf = 0, cdf_min = 0;
    for (int i = 0; i < 256; i++) {
        cdf += hist[i];
        if (cdf_min == 0 && cdf > 0) cdf_min = cdf;
        uint32_t denom = (total > cdf_min) ? (total - cdf_min) : 1;
        int v = (int)(((uint64_t)(cdf - cdf_min) * 255ULL) / denom);
        lut[i] = (uint8_t)clampi(v, 0, 255);
    }
}

void maix_flt_histeq_mix(uint16_t *fb, int w, int h, bool adaptive, float clip_limit, float mix)
{
    if (!fb || w < 8 || h < 8) return;
    int n = w * h;
    int mix_q8 = clampi((int)(mix * 256.0f + 0.5f), 0, 256);

    if (!adaptive) {
        uint32_t hist[256] = {0};
        for (int i = 0; i < n; i++) hist[p_luma(fb[i])]++;
        uint8_t lut[256];
        build_hist_lut(hist, (uint32_t)n, clip_limit, lut);
        for (int i = 0; i < n; i++) {
            uint16_t p = fb[i];
            int r = (p >> 8) & 0xF8, g = (p >> 3) & 0xFC, b = (p << 3) & 0xF8;
            int y0 = (r * 77 + g * 150 + b * 29) >> 8;
            int dy = ((lut[y0] - y0) * mix_q8) >> 8;
            fb[i] = pack565(r + dy, g + dy, b + dy);
        }
        return;
    }

    const int TX = 4, TY = 4;
    static uint8_t tluts[4][4][256];
    int tw = w / TX, th = h / TY;
    if (clip_limit <= 0.0f) clip_limit = 3.0f;

    for (int ty = 0; ty < TY; ty++) {
        int y0 = ty * th, y1 = (ty == TY - 1) ? h : (ty + 1) * th;
        for (int tx = 0; tx < TX; tx++) {
            int x0 = tx * tw, x1 = (tx == TX - 1) ? w : (tx + 1) * tw;
            uint32_t hist[256] = {0};
            uint32_t cnt = 0;
            for (int y = y0; y < y1; y++) {
                const uint16_t *row = fb + y * w;
                for (int x = x0; x < x1; x++) {
                    hist[p_luma(row[x])]++;
                    cnt++;
                }
            }
            build_hist_lut(hist, cnt, clip_limit, tluts[ty][tx]);
        }
    }

    for (int y = 0; y < h; y++) {
        float fy = ((float)y + 0.5f) / (float)th - 0.5f;
        int ty0 = clampi((int)floorf(fy), 0, TY - 1);
        int ty1 = clampi(ty0 + 1, 0, TY - 1);
        int wy = clampi((int)((fy - (float)ty0) * 256.0f), 0, 256);
        uint16_t *row = fb + y * w;
        for (int x = 0; x < w; x++) {
            float fx = ((float)x + 0.5f) / (float)tw - 0.5f;
            int tx0 = clampi((int)floorf(fx), 0, TX - 1);
            int tx1 = clampi(tx0 + 1, 0, TX - 1);
            int wx = clampi((int)((fx - (float)tx0) * 256.0f), 0, 256);

            uint16_t p = row[x];
            int r = (p >> 8) & 0xF8, g = (p >> 3) & 0xFC, b = (p << 3) & 0xF8;
            int y0 = (r * 77 + g * 150 + b * 29) >> 8;

            int v00 = tluts[ty0][tx0][y0], v10 = tluts[ty0][tx1][y0];
            int v01 = tluts[ty1][tx0][y0], v11 = tluts[ty1][tx1][y0];
            int top = (v00 * (256 - wx) + v10 * wx) >> 8;
            int bot = (v01 * (256 - wx) + v11 * wx) >> 8;
            int y1 = (top * (256 - wy) + bot * wy) >> 8;
            int dy = ((y1 - y0) * mix_q8) >> 8;
            row[x] = pack565(r + dy, g + dy, b + dy);
        }
    }
}

void maix_flt_histeq(uint16_t *fb, int w, int h, bool adaptive, float clip_limit)
{
    maix_flt_histeq_mix(fb, w, h, adaptive, clip_limit, 1.0f);
}

/* ============================================================================
 * 11. Gamma, Negate/Mix, Grayscale/Mode, Rainbow/Palettes
 * ============================================================================ */
void maix_flt_gamma_corr(uint16_t *fb, int w, int h, float gamma, float contrast, float brightness)
{
    if (!fb || w <= 0 || h <= 0) return;
    if (gamma < 0.1f) gamma = 0.1f;
    if (gamma > 5.0f) gamma = 5.0f;
    float inv_g = 1.0f / gamma;

    uint8_t rlut[32], glut[64], blut[32];
    for (int i = 0; i < 32; i++) {
        float x = (float)i / 31.0f;
        float y = powf(x, inv_g) * contrast + brightness;
        rlut[i] = blut[i] = (uint8_t)clampi((int)(y * 31.0f + 0.5f), 0, 31);
    }
    for (int i = 0; i < 64; i++) {
        float x = (float)i / 63.0f;
        float y = powf(x, inv_g) * contrast + brightness;
        glut[i] = (uint8_t)clampi((int)(y * 63.0f + 0.5f), 0, 63);
    }
    int n = w * h;
    for (int i = 0; i < n; i++) {
        uint16_t p = fb[i];
        fb[i] = (uint16_t)((rlut[(p >> 11) & 31] << 11) | (glut[(p >> 5) & 63] << 5) | blut[p & 31]);
    }
}

void maix_flt_negate(uint16_t *fb, int w, int h)
{
    if (!fb || w <= 0 || h <= 0) return;
    int n = w * h;
    for (int i = 0; i < n; i++) fb[i] = (uint16_t)(~fb[i]);
}

void maix_flt_negate_mix(uint16_t *fb, int w, int h, float mix)
{
    if (!fb || w <= 0 || h <= 0) return;
    if (mix >= 0.98f) {
        maix_flt_negate(fb, w, h);
        return;
    }
    int m = clampi((int)(mix * 256.0f + 0.5f), 0, 256);
    int inv = 256 - m;
    int n = w * h;
    for (int i = 0; i < n; i++) {
        uint16_t p = fb[i];
        int r = (p >> 11) & 31, g = (p >> 5) & 63, b = p & 31;
        int ro = (r * inv + (31 - r) * m) >> 8;
        int go = (g * inv + (63 - g) * m) >> 8;
        int bo = (b * inv + (31 - b) * m) >> 8;
        fb[i] = (uint16_t)((ro << 11) | (go << 5) | bo);
    }
}

void maix_flt_grayscale_params(uint16_t *fb, int w, int h, int mode, float contrast)
{
    if (!fb || w <= 0 || h <= 0) return;
    int c_q8 = clampi((int)(contrast * 256.0f + 0.5f), 64, 768);
    int n = w * h;
    for (int i = 0; i < n; i++) {
        uint16_t p = fb[i];
        int y;
        if (mode == 1)      y = (p >> 8) & 0xF8;
        else if (mode == 2) y = (p >> 3) & 0xFC;
        else if (mode == 3) y = (p << 3) & 0xF8;
        else                y = p_luma(p);
        if (c_q8 != 256) {
            y = clampi((((y - 128) * c_q8) >> 8) + 128, 0, 255);
        }
        fb[i] = (uint16_t)(((y & 0xF8) << 8) | ((y & 0xFC) << 3) | (y >> 3));
    }
}

void maix_flt_grayscale(uint16_t *fb, int w, int h)
{
    maix_flt_grayscale_params(fb, w, h, 0, 1.0f);
}

void maix_flt_rainbow_params(uint16_t *fb, int w, int h, int palette, float gain)
{
    if (!fb || w <= 0 || h <= 0) return;
    static uint16_t luts[3][256];
    static bool ready = false;
    if (!ready) {
        static const uint8_t stops[3][7][3] = {
            { /* 0: Ironbow */
                {0,0,16}, {32,0,128}, {140,0,180}, {225,25,30}, {255,130,0}, {255,235,30}, {255,255,255}
            },
            { /* 1: Jet */
                {0,0,128}, {0,0,255}, {0,180,255}, {0,255,120}, {255,240,0}, {255,80,0}, {140,0,0}
            },
            { /* 2: Hot */
                {0,0,0}, {90,0,0}, {190,0,0}, {255,60,0}, {255,160,0}, {255,240,60}, {255,255,255}
            }
        };
        for (int p = 0; p < 3; p++) {
            for (int i = 0; i < 256; i++) {
                float t = (float)i * 6.0f / 255.0f;
                int idx = (int)t;
                if (idx >= 6) idx = 5;
                float f = t - (float)idx;
                int r = (int)(stops[p][idx][0] + (stops[p][idx + 1][0] - stops[p][idx][0]) * f);
                int g = (int)(stops[p][idx][1] + (stops[p][idx + 1][1] - stops[p][idx][1]) * f);
                int b = (int)(stops[p][idx][2] + (stops[p][idx + 1][2] - stops[p][idx][2]) * f);
                luts[p][i] = pack565(r, g, b);
            }
        }
        ready = true;
    }
    int pal = clampi(palette, 0, 2);
    int g_q8 = clampi((int)(gain * 256.0f + 0.5f), 64, 768);
    int n = w * h;
    for (int i = 0; i < n; i++) {
        int y = (p_luma(fb[i]) * g_q8) >> 8;
        if (y > 255) y = 255;
        fb[i] = luts[pal][y];
    }
}

void maix_flt_rainbow(uint16_t *fb, int w, int h)
{
    maix_flt_rainbow_params(fb, w, h, 0, 1.0f);
}

/* ============================================================================
 * 12. Binary Thresholding (Otsu + Offset & CIE-LAB)
 * ============================================================================ */
void maix_flt_binary_otsu_off(uint16_t *fb, int w, int h, int offset, bool invert)
{
    if (!fb || w <= 0 || h <= 0) return;
    int n = w * h;
    uint32_t hist[256] = {0};
    uint64_t sum_all = 0;
    for (int i = 0; i < n; i++) {
        int y = p_luma(fb[i]);
        hist[y]++;
        sum_all += (uint64_t)y;
    }
    uint64_t sum_b = 0;
    uint32_t w_b = 0;
    float best_var = -1.0f;
    int thr = 128;
    for (int t = 0; t < 256; t++) {
        w_b += hist[t];
        if (w_b == 0) continue;
        uint32_t w_f = (uint32_t)n - w_b;
        if (w_f == 0) break;
        sum_b += (uint64_t)t * hist[t];
        float m_b = (float)sum_b / (float)w_b;
        float m_f = (float)(sum_all - sum_b) / (float)w_f;
        float diff = m_b - m_f;
        float var = (float)w_b * (float)w_f * diff * diff;
        if (var > best_var) {
            best_var = var;
            thr = t;
        }
    }
    thr = clampi(thr + offset, 1, 254);
    uint16_t hi = invert ? 0x0000 : 0xFFFF;
    uint16_t lo = invert ? 0xFFFF : 0x0000;
    for (int i = 0; i < n; i++) {
        fb[i] = (p_luma(fb[i]) >= thr) ? hi : lo;
    }
}

void maix_flt_binary_otsu(uint16_t *fb, int w, int h, bool invert)
{
    maix_flt_binary_otsu_off(fb, w, h, 0, invert);
}

void maix_flt_binary_lab(uint16_t *fb, int w, int h,
                         const maix_lab_thresh_t *thresholds, int num_thresh, bool invert)
{
    if (!fb || w <= 0 || h <= 0) return;
    if (!thresholds || num_thresh <= 0) {
        maix_flt_binary_otsu(fb, w, h, invert);
        return;
    }
    uint16_t hi = invert ? 0x0000 : 0xFFFF;
    uint16_t lo = invert ? 0xFFFF : 0x0000;
    int n = w * h;
    for (int i = 0; i < n; i++) {
        uint16_t p = fb[i];
        int r = (p >> 8) & 0xF8;
        int g = (p >> 3) & 0xFC;
        int b = (p << 3) & 0xF8;
        int L = (r * 77 + g * 150 + b * 29) * 100 / 65280;
        int A = ((r - g) * 100) / 255;
        int B = (((r + g) / 2 - b) * 100) / 255;
        bool match = false;
        for (int t = 0; t < num_thresh; t++) {
            if (L >= thresholds[t].l_min && L <= thresholds[t].l_max &&
                A >= thresholds[t].a_min && A <= thresholds[t].a_max &&
                B >= thresholds[t].b_min && B <= thresholds[t].b_max) {
                match = true;
                break;
            }
        }
        fb[i] = match ? hi : lo;
    }
}

/* ============================================================================
 * 13. Cartoon Cel-Shading + Bold Contour Ink
 * ============================================================================ */
void maix_flt_cartoon_params(uint16_t *fb, int w, int h, int levels, int edge_thr, float smooth_sigma)
{
    if (!fb || w < 3 || h < 3 || !ensure_scratch(w * h) || !ensure_scratch_gray1(w * h)) return;
    int n = w * h;
    for (int i = 0; i < n; i++) s_gray1[i] = (uint8_t)p_luma(fb[i]);

    levels = clampi(levels, 2, 12);
    edge_thr = clampi(edge_thr, 30, 300);
    int r_step = 31 / levels; if (r_step < 1) r_step = 1;
    int g_step = 63 / levels; if (g_step < 1) g_step = 1;

    maix_flt_bilateral(fb, w, h, 1, smooth_sigma, 1.5f);
    for (int y = 1; y < h - 1; y++) {
        const uint8_t *g0 = s_gray1 + (y - 1) * w;
        const uint8_t *g1 = s_gray1 + y * w;
        const uint8_t *g2 = s_gray1 + (y + 1) * w;
        uint16_t *row = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            int gx = -g0[x - 1] + g0[x + 1] - 2 * g1[x - 1] + 2 * g1[x + 1] - g2[x - 1] + g2[x + 1];
            int gy = -g0[x - 1] - 2 * g0[x] - g0[x + 1] + g2[x - 1] + 2 * g2[x] + g2[x + 1];
            int mag = abs(gx) + abs(gy);
            if (mag > edge_thr) {
                row[x] = 0x0841;
            } else {
                uint16_t p = row[x];
                int r = ((((p >> 11) & 31) + r_step / 2) / r_step) * r_step;
                int g = ((((p >> 5) & 63) + g_step / 2) / g_step) * g_step;
                int b = (((p & 31) + r_step / 2) / r_step) * r_step;
                row[x] = pack565_raw(r, g, b);
            }
        }
        flt_maybe_yield(y, w, h);
    }
}

void maix_flt_cartoon(uint16_t *fb, int w, int h, int size)
{
    (void)size;
    maix_flt_cartoon_params(fb, w, h, 6, 140, 0.22f);
}

/* ============================================================================
 * 14. Canny Edge Detector
 * ============================================================================ */
void maix_flt_canny(uint16_t *fb, int w, int h, int low_th, int high_th)
{
    if (!fb || w < 5 || h < 5 || !ensure_scratch(w * h) ||
        !ensure_scratch_gray1(w * h) || !ensure_scratch_gray2(w * h)) return;
    if (low_th <= 0) low_th = 45;
    if (high_th <= low_th) high_th = low_th * 2 + 20;

    int n = w * h;
    for (int i = 0; i < n; i++) s_gray1[i] = (uint8_t)p_luma(fb[i]);
    memset(s_gray2, 0, (size_t)n);
    for (int y = 1; y < h - 1; y++) {
        const uint8_t *r0 = s_gray1 + (y - 1) * w;
        const uint8_t *r1 = s_gray1 + y * w;
        const uint8_t *r2 = s_gray1 + (y + 1) * w;
        uint8_t *o = s_gray2 + y * w;
        for (int x = 1; x < w - 1; x++) {
            int v = r0[x - 1] + 2 * r0[x] + r0[x + 1] +
                    2 * r1[x - 1] + 4 * r1[x] + 2 * r1[x + 1] +
                    r2[x - 1] + 2 * r2[x] + r2[x + 1];
            o[x] = (uint8_t)(v >> 4);
        }
        flt_maybe_yield(y, w, h);
    }

    memset(s_tmp1, 0, (size_t)n * sizeof(uint16_t));
    memset(s_gray1, 0, (size_t)n);
    for (int y = 1; y < h - 1; y++) {
        const uint8_t *r0 = s_gray2 + (y - 1) * w;
        const uint8_t *r1 = s_gray2 + y * w;
        const uint8_t *r2 = s_gray2 + (y + 1) * w;
        for (int x = 1; x < w - 1; x++) {
            int gx = -r0[x - 1] + r0[x + 1] - 2 * r1[x - 1] + 2 * r1[x + 1] - r2[x - 1] + r2[x + 1];
            int gy = -r0[x - 1] - 2 * r0[x] - r0[x + 1] + r2[x - 1] + 2 * r2[x] + r2[x + 1];
            int ax = abs(gx), ay = abs(gy);
            int mag = ax + ay;
            if (mag > 1020) mag = 1020;
            s_tmp1[y * w + x] = (uint16_t)mag;
            uint8_t dir;
            if (ax > ay * 2) dir = 0;
            else if (ay > ax * 2) dir = 2;
            else dir = ((gx ^ gy) >= 0) ? 1 : 3;
            s_gray1[y * w + x] = dir;
        }
        flt_maybe_yield(y, w, h);
    }

    memset(s_gray2, 0, (size_t)n);
    for (int y = 2; y < h - 2; y++) {
        for (int x = 2; x < w - 2; x++) {
            int idx = y * w + x;
            uint16_t m = s_tmp1[idx];
            if (m < (uint16_t)low_th) continue;
            uint8_t d = s_gray1[idx];
            uint16_t m1, m2;
            if (d == 0)      { m1 = s_tmp1[idx - 1];     m2 = s_tmp1[idx + 1]; }
            else if (d == 2) { m1 = s_tmp1[idx - w];     m2 = s_tmp1[idx + w]; }
            else if (d == 1) { m1 = s_tmp1[idx - w - 1]; m2 = s_tmp1[idx + w + 1]; }
            else             { m1 = s_tmp1[idx - w + 1]; m2 = s_tmp1[idx + w - 1]; }
            if (m >= m1 && m >= m2) {
                s_gray2[idx] = (m >= (uint16_t)high_th) ? 2 : 1;
            }
        }
        flt_maybe_yield(y, w, h);
    }

    memset(fb, 0, (size_t)n * sizeof(uint16_t));
    for (int y = 2; y < h - 2; y++) {
        for (int x = 2; x < w - 2; x++) {
            int idx = y * w + x;
            uint8_t c = s_gray2[idx];
            if (c == 2) {
                fb[idx] = 0xFFFF;
            } else if (c == 1) {
                if (s_gray2[idx - 1] == 2 || s_gray2[idx + 1] == 2 ||
                    s_gray2[idx - w] == 2 || s_gray2[idx + w] == 2 ||
                    s_gray2[idx - w - 1] == 2 || s_gray2[idx - w + 1] == 2 ||
                    s_gray2[idx + w - 1] == 2 || s_gray2[idx + w + 1] == 2) {
                    fb[idx] = 0xFFFF;
                }
            }
        }
        flt_maybe_yield(y, w, h);
    }
}

/* ============================================================================
 * 15. Chromaticity Invariance & Illumination Invariance
 * ============================================================================ */
void maix_flt_chrominvar_scale(uint16_t *fb, int w, int h, int scale)
{
    if (!fb || w <= 0 || h <= 0) return;
    scale = clampi(scale, 128, 960);
    int n = w * h;
    for (int i = 0; i < n; i++) {
        uint16_t p = fb[i];
        int r = ((p >> 8) & 0xF8) + 4;
        int g = ((p >> 3) & 0xFC) + 2;
        int b = ((p << 3) & 0xF8) + 4;
        int s = r + g + b;
        if (s < 12) {
            fb[i] = 0;
            continue;
        }
        fb[i] = pack565((r * scale) / s, (g * scale) / s, (b * scale) / s);
    }
}

void maix_flt_chrominvar(uint16_t *fb, int w, int h)
{
    maix_flt_chrominvar_scale(fb, w, h, 480);
}

void maix_flt_illuminvar_params(uint16_t *fb, int w, int h, float alpha, float gain)
{
    if (!fb || w <= 0 || h <= 0) return;
    static float log_lut[256];
    static bool ready = false;
    if (!ready) {
        for (int i = 0; i < 256; i++) log_lut[i] = logf((float)(i + 1) / 256.0f);
        ready = true;
    }
    alpha = clampf(alpha, 0.05f, 0.95f);
    gain = clampf(gain, 80.0f, 400.0f);
    int n = w * h;
    for (int i = 0; i < n; i++) {
        uint16_t p = fb[i];
        int r = (p >> 8) & 0xF8;
        int g = (p >> 3) & 0xFC;
        int b = (p << 3) & 0xF8;
        float inv = 0.5f + log_lut[g] - alpha * log_lut[b] - (1.0f - alpha) * log_lut[r];
        int v = clampi((int)(inv * gain), 0, 255);
        fb[i] = pack565(v, v, v);
    }
}

void maix_flt_illuminvar(uint16_t *fb, int w, int h)
{
    maix_flt_illuminvar_params(fb, w, h, 0.42f, 220.0f);
}

/* ============================================================================
 * 16. Geometric LUT Transforms: Lens Correction, Linear Polar, Log Polar
 * ============================================================================ */
static void apply_cached_warp(uint16_t *fb, int w, int h)
{
    int n = w * h;
    memcpy(s_tmp1, fb, (size_t)n * sizeof(uint16_t));
    for (int i = 0; i < n; i++) {
        int32_t si = s_warp_lut[i];
        fb[i] = (si >= 0) ? s_tmp1[si] : 0;
    }
}

void maix_flt_lens_corr(uint16_t *fb, int w, int h, float strength, float zoom)
{
    if (!fb || w < 8 || h < 8 || !ensure_scratch(w * h)) return;
    if (zoom <= 0.1f) zoom = 1.0f;
    if (strength < 0.05f) strength = 0.05f;

    /* Hi-res path: compute mapping directly on the fly (avoids 8MB warp LUT in PSRAM) */
    if (w * h > FLT_LO_MAX_PIX) {
        int n = w * h;
        memcpy(s_tmp1, fb, (size_t)n * sizeof(uint16_t));
        float hw = 0.5f * (float)w;
        float hh = 0.5f * (float)h;
        float corr_r = sqrtf((float)(w * w + h * h)) / strength;
        for (int y = 0; y < h; y++) {
            float dy = ((float)y - hh) / zoom;
            uint16_t *out = fb + (size_t)y * w;
            for (int x = 0; x < w; x++) {
                float dx = ((float)x - hw) / zoom;
                float r = sqrtf(dx * dx + dy * dy) / corr_r;
                float theta = (r < 1e-5f) ? 1.0f : (atanf(r) / r);
                int sx = (int)(hw + dx * theta + 0.5f);
                int sy = (int)(hh + dy * theta + 0.5f);
                out[x] = (sx >= 0 && sx < w && sy >= 0 && sy < h) ? s_tmp1[(size_t)sy * w + sx] : 0;
            }
            flt_maybe_yield(y, w, h);
        }
        return;
    }

    if (!ensure_warp_lut()) return;
    if (s_warp_kind != WARP_LENS || s_warp_w != w || s_warp_h != h ||
        fabsf(s_warp_p1 - strength) > 1e-3f || fabsf(s_warp_p2 - zoom) > 1e-3f) {
        float hw = 0.5f * (float)w;
        float hh = 0.5f * (float)h;
        float corr_r = sqrtf((float)(w * w + h * h)) / strength;
        for (int y = 0; y < h; y++) {
            float dy = ((float)y - hh) / zoom;
            for (int x = 0; x < w; x++) {
                float dx = ((float)x - hw) / zoom;
                float r = sqrtf(dx * dx + dy * dy) / corr_r;
                float theta = (r < 1e-5f) ? 1.0f : (atanf(r) / r);
                int sx = (int)(hw + dx * theta + 0.5f);
                int sy = (int)(hh + dy * theta + 0.5f);
                s_warp_lut[y * w + x] = (sx >= 0 && sx < w && sy >= 0 && sy < h) ? (sy * w + sx) : -1;
            }
        }
        s_warp_kind = WARP_LENS;
        s_warp_w = w; s_warp_h = h;
        s_warp_p1 = strength; s_warp_p2 = zoom;
    }
    apply_cached_warp(fb, w, h);
}

void maix_flt_linpolar(uint16_t *fb, int w, int h, bool reverse)
{
    if (!fb || w < 8 || h < 8 || !ensure_scratch(w * h)) return;

    if (w * h > FLT_LO_MAX_PIX) {
        int n = w * h;
        memcpy(s_tmp1, fb, (size_t)n * sizeof(uint16_t));
        float cx = 0.5f * (float)w;
        float cy = 0.5f * (float)h;
        float max_r = 0.5f * (float)(w < h ? w : h);
        const float two_pi = 6.283185307f;
        for (int y = 0; y < h; y++) {
            uint16_t *out = fb + (size_t)y * w;
            float a_fwd = ((float)y / (float)h) * two_pi;
            float ca_fwd = cosf(a_fwd), sa_fwd = sinf(a_fwd);
            for (int x = 0; x < w; x++) {
                int sx, sy;
                if (!reverse) {
                    float r = ((float)x / (float)w) * max_r;
                    sx = (int)(cx + r * ca_fwd + 0.5f);
                    sy = (int)(cy + r * sa_fwd + 0.5f);
                } else {
                    float dx = (float)x - cx;
                    float dy = (float)y - cy;
                    float r = sqrtf(dx * dx + dy * dy);
                    float a = atan2f(dy, dx);
                    if (a < 0.0f) a += two_pi;
                    sx = (int)((r / max_r) * (float)w);
                    sy = (int)((a / two_pi) * (float)h);
                }
                out[x] = (sx >= 0 && sx < w && sy >= 0 && sy < h) ? s_tmp1[(size_t)sy * w + sx] : 0;
            }
            flt_maybe_yield(y, w, h);
        }
        return;
    }

    if (!ensure_warp_lut()) return;
    if (s_warp_kind != WARP_LINPOLAR || s_warp_w != w || s_warp_h != h || s_warp_rev != reverse) {
        float cx = 0.5f * (float)w;
        float cy = 0.5f * (float)h;
        float max_r = 0.5f * (float)(w < h ? w : h);
        const float two_pi = 6.283185307f;
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int sx, sy;
                if (!reverse) {
                    float r = ((float)x / (float)w) * max_r;
                    float a = ((float)y / (float)h) * two_pi;
                    sx = (int)(cx + r * cosf(a) + 0.5f);
                    sy = (int)(cy + r * sinf(a) + 0.5f);
                } else {
                    float dx = (float)x - cx;
                    float dy = (float)y - cy;
                    float r = sqrtf(dx * dx + dy * dy);
                    float a = atan2f(dy, dx);
                    if (a < 0.0f) a += two_pi;
                    sx = (int)((r / max_r) * (float)w);
                    sy = (int)((a / two_pi) * (float)h);
                }
                s_warp_lut[y * w + x] = (sx >= 0 && sx < w && sy >= 0 && sy < h) ? (sy * w + sx) : -1;
            }
        }
        s_warp_kind = WARP_LINPOLAR;
        s_warp_w = w; s_warp_h = h; s_warp_rev = reverse;
    }
    apply_cached_warp(fb, w, h);
}

void maix_flt_logpolar(uint16_t *fb, int w, int h, bool reverse)
{
    if (!fb || w < 8 || h < 8 || !ensure_scratch(w * h)) return;

    if (w * h > FLT_LO_MAX_PIX) {
        int n = w * h;
        memcpy(s_tmp1, fb, (size_t)n * sizeof(uint16_t));
        float cx = 0.5f * (float)w;
        float cy = 0.5f * (float)h;
        float max_r = 0.5f * (float)(w < h ? w : h);
        float log_max = logf(max_r + 1.0f);
        const float two_pi = 6.283185307f;
        for (int y = 0; y < h; y++) {
            uint16_t *out = fb + (size_t)y * w;
            float a_fwd = ((float)y / (float)h) * two_pi;
            float ca_fwd = cosf(a_fwd), sa_fwd = sinf(a_fwd);
            for (int x = 0; x < w; x++) {
                int sx, sy;
                if (!reverse) {
                    float r = expf(((float)x / (float)w) * log_max) - 1.0f;
                    sx = (int)(cx + r * ca_fwd + 0.5f);
                    sy = (int)(cy + r * sa_fwd + 0.5f);
                } else {
                    float dx = (float)x - cx;
                    float dy = (float)y - cy;
                    float r = sqrtf(dx * dx + dy * dy);
                    float a = atan2f(dy, dx);
                    if (a < 0.0f) a += two_pi;
                    sx = (int)((logf(r + 1.0f) / log_max) * (float)w);
                    sy = (int)((a / two_pi) * (float)h);
                }
                out[x] = (sx >= 0 && sx < w && sy >= 0 && sy < h) ? s_tmp1[(size_t)sy * w + sx] : 0;
            }
            flt_maybe_yield(y, w, h);
        }
        return;
    }

    if (!ensure_warp_lut()) return;
    if (s_warp_kind != WARP_LOGPOLAR || s_warp_w != w || s_warp_h != h || s_warp_rev != reverse) {
        float cx = 0.5f * (float)w;
        float cy = 0.5f * (float)h;
        float max_r = 0.5f * (float)(w < h ? w : h);
        float log_max = logf(max_r + 1.0f);
        const float two_pi = 6.283185307f;
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int sx, sy;
                if (!reverse) {
                    float r = expf(((float)x / (float)w) * log_max) - 1.0f;
                    float a = ((float)y / (float)h) * two_pi;
                    sx = (int)(cx + r * cosf(a) + 0.5f);
                    sy = (int)(cy + r * sinf(a) + 0.5f);
                } else {
                    float dx = (float)x - cx;
                    float dy = (float)y - cy;
                    float r = sqrtf(dx * dx + dy * dy);
                    float a = atan2f(dy, dx);
                    if (a < 0.0f) a += two_pi;
                    sx = (int)((logf(r + 1.0f) / log_max) * (float)w);
                    sy = (int)((a / two_pi) * (float)h);
                }
                s_warp_lut[y * w + x] = (sx >= 0 && sx < w && sy >= 0 && sy < h) ? (sy * w + sx) : -1;
            }
        }
        s_warp_kind = WARP_LOGPOLAR;
        s_warp_w = w; s_warp_h = h; s_warp_rev = reverse;
    }
    apply_cached_warp(fb, w, h);
}

/* ============================================================================
 * Parameterized Filter & Pipeline Dispatchers
 * ============================================================================ */
static void apply_one_cfg_locked(maix_filter_id_t id, const maix_filter_cfg_t *cfg, uint16_t *fb, int w, int h)
{
    if (!fb || !cfg || id == MAIX_FLT_NONE || (unsigned)id >= MAIX_FLT_COUNT) return;
    const float p0 = cfg->params[0];
    const float p1 = cfg->params[1];
    const float p2 = cfg->params[2];

    switch (id) {
    case MAIX_FLT_XOR_CONTRAST:
        maix_flt_xor_params(fb, w, h, p0, (int)lrintf(p1));
        break;
    case MAIX_FLT_GAUSSIAN: {
        int passes = clampi((int)lrintf(p1), 1, 3);
        for (int i = 0; i < passes; i++) maix_flt_gaussian(fb, w, h, (int)lrintf(p0));
        break;
    }
    case MAIX_FLT_MEAN: {
        int passes = clampi((int)lrintf(p1), 1, 3);
        for (int i = 0; i < passes; i++) maix_flt_mean(fb, w, h, (int)lrintf(p0));
        break;
    }
    case MAIX_FLT_MEDIAN: {
        int passes = clampi((int)lrintf(p1), 1, 2);
        for (int i = 0; i < passes; i++) maix_flt_median(fb, w, h, 1, p0);
        break;
    }
    case MAIX_FLT_MODE: {
        int passes = clampi((int)lrintf(p1), 1, 2);
        for (int i = 0; i < passes; i++) maix_flt_mode_bits(fb, w, h, (int)lrintf(p0));
        break;
    }
    case MAIX_FLT_MIDPOINT: {
        int passes = clampi((int)lrintf(p1), 1, 2);
        for (int i = 0; i < passes; i++) maix_flt_midpoint(fb, w, h, 1, p0);
        break;
    }
    case MAIX_FLT_BILATERAL:
        maix_flt_bilateral(fb, w, h, 1, p0, p1);
        break;
    case MAIX_FLT_LAPLACIAN:
        maix_flt_laplacian_gain(fb, w, h, p0, p1 >= 0.5f);
        break;
    case MAIX_FLT_SHARPEN:
        maix_flt_sharpen_amount(fb, w, h, p0);
        break;
    case MAIX_FLT_ERODE:
        maix_flt_erode(fb, w, h, (int)lrintf(p0));
        break;
    case MAIX_FLT_DILATE:
        maix_flt_dilate(fb, w, h, (int)lrintf(p0));
        break;
    case MAIX_FLT_MORPH_OPEN:
        maix_flt_open(fb, w, h, (int)lrintf(p0));
        break;
    case MAIX_FLT_MORPH_CLOSE:
        maix_flt_close(fb, w, h, (int)lrintf(p0));
        break;
    case MAIX_FLT_HISTEQ:
        maix_flt_histeq_mix(fb, w, h, false, p0, p1);
        break;
    case MAIX_FLT_CLAHE:
        maix_flt_histeq_mix(fb, w, h, true, p0, p1);
        break;
    case MAIX_FLT_GAMMA_CORR:
        maix_flt_gamma_corr(fb, w, h, p0, p1, p2);
        break;
    case MAIX_FLT_NEGATE:
        maix_flt_negate_mix(fb, w, h, p0);
        break;
    case MAIX_FLT_BINARY:
        maix_flt_binary_otsu_off(fb, w, h, (int)lrintf(p0), p1 >= 0.5f);
        break;
    case MAIX_FLT_CARTOON:
        maix_flt_cartoon_params(fb, w, h, (int)lrintf(p0), (int)lrintf(p1), p2);
        break;
    case MAIX_FLT_CANNY:
        maix_flt_canny(fb, w, h, (int)lrintf(p0), (int)lrintf(p1));
        break;
    case MAIX_FLT_GRAYSCALE:
        maix_flt_grayscale_params(fb, w, h, (int)lrintf(p0), p1);
        break;
    case MAIX_FLT_RAINBOW:
        maix_flt_rainbow_params(fb, w, h, (int)lrintf(p0), p1);
        break;
    case MAIX_FLT_CHROMINVAR:
        maix_flt_chrominvar_scale(fb, w, h, (int)lrintf(p0));
        break;
    case MAIX_FLT_ILLUMINVAR:
        maix_flt_illuminvar_params(fb, w, h, p0, p1);
        break;
    case MAIX_FLT_LENS_CORR:
        maix_flt_lens_corr(fb, w, h, p0, p1);
        break;
    case MAIX_FLT_LINPOLAR:
        maix_flt_linpolar(fb, w, h, p0 >= 0.5f);
        break;
    case MAIX_FLT_LOGPOLAR:
        maix_flt_logpolar(fb, w, h, p0 >= 0.5f);
        break;
    default:
        break;
    }
}

void maix_filter_apply_one_cfg(maix_filter_id_t id, const maix_filter_cfg_t *cfg, uint16_t *fb, int w, int h)
{
    if (!fb || !cfg || id == MAIX_FLT_NONE || (unsigned)id >= MAIX_FLT_COUNT) return;
    ensure_pipe_init();
    if (s_exec_lock) xSemaphoreTake(s_exec_lock, portMAX_DELAY);
    apply_one_cfg_locked(id, cfg, fb, w, h);
    if (s_exec_lock) xSemaphoreGive(s_exec_lock);
}

void maix_filter_pipeline_apply(const maix_filter_pipeline_t *pipe, uint16_t *fb, int w, int h)
{
    if (!pipe || !fb) return;
    ensure_pipe_init();
    bool hires = (w * h > FLT_LO_MAX_PIX);
    if (s_exec_lock) xSemaphoreTake(s_exec_lock, portMAX_DELAY);
    for (int i = 1; i < MAIX_FLT_COUNT; i++) {
        if (pipe->cfg[i].enabled) {
            apply_one_cfg_locked((maix_filter_id_t)i, &pipe->cfg[i], fb, w, h);
            if (hires) vTaskDelay(1);
        }
    }
    if (s_exec_lock) xSemaphoreGive(s_exec_lock);
}

void maix_filter_apply_active_pipeline(uint16_t *fb, int w, int h)
{
    if (!fb) return;
    ensure_pipe_init();
    maix_filter_pipeline_t snap;
    bool any = false;
    if (s_pipe_lock) xSemaphoreTake(s_pipe_lock, portMAX_DELAY);
    for (int i = 1; i < MAIX_FLT_COUNT; i++) {
        if (s_active_pipe.cfg[i].enabled) {
            any = true;
            break;
        }
    }
    if (any) snap = s_active_pipe;
    if (s_pipe_lock) xSemaphoreGive(s_pipe_lock);
    if (any) {
        maix_filter_pipeline_apply(&snap, fb, w, h);
    }
}

void maix_filter_apply_preset(maix_filter_id_t id, uint16_t *fb, int w, int h)
{
    if (!fb || id == MAIX_FLT_NONE || (unsigned)id >= MAIX_FLT_COUNT) return;
    maix_filter_cfg_t def = {0};
    def.enabled = true;
    for (int p = 0; p < k_flt_meta[id].num_params && p < MAIX_FLT_MAX_PARAMS; p++) {
        def.params[p] = k_flt_meta[id].params[p].def_val;
    }
    maix_filter_apply_one_cfg(id, &def, fb, w, h);
}

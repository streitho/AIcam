#include "maix_camera.h"
#include "maix_hw.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "bsp/esp32_p4_eye.h"
#include "driver/i2c_master.h"
#include "driver/jpeg_encode.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "esp_video_device.h"

#ifndef MAP_FAILED
#define MAP_FAILED ((void *)-1)
#endif

static const char *TAG = "maix_cam";

#define CAM_MMAP_BUFS          2
#define CAM_JPEG_MAX_BYTES     (192 * 1024)
#define CAM_HIRES_JPG_MAX      (512 * 1024)
#define CAM_REC_QUEUE_LEN      10
#define CAM_AVI_HDR_SIZE       224

typedef struct {
    uint8_t *data;
    uint32_t len;
} rec_pkt_t;

static maix_cam_status_t s_st = {
    .zoom = 1.0f,
    .exposure_us = 16667,
    .status = "Initializing MIPI-CSI...",
};

static SemaphoreHandle_t s_frame_lock = NULL;
static SemaphoreHandle_t s_jpg_lock = NULL;
static SemaphoreHandle_t s_i2c_lock = NULL;
static SemaphoreHandle_t s_rec_lock = NULL;
static SemaphoreHandle_t s_photo_done_sem = NULL;
static i2c_master_dev_handle_t s_ov_i2c = NULL;
static volatile bool s_exp_apply_req = false;
static volatile bool s_exp_auto_eval_req = false;
static volatile uint32_t s_exp_target_us = 16667;
static volatile bool s_iso_apply_req = false;
static volatile bool s_iso_auto_eval_req = false;
static volatile bool s_iso_target_manual = true;
static volatile uint16_t s_iso_target_val = 100; /* 100..3200 */
static uint16_t *s_raw_frame = NULL;    /* 320x240 RGB565 latest raw sensor frame */
static uint32_t s_raw_seq = 0;

static jpeg_encoder_handle_t s_jpg_enc = NULL;
static uint8_t *s_jpg_in = NULL;
static size_t s_jpg_in_cap = 0;
static uint8_t *s_jpg_out = NULL;
static size_t s_jpg_out_cap = 0;
static uint8_t *s_latest_jpg = NULL;
static size_t s_latest_jpg_len = 0;
static int64_t s_last_jpg_us = 0;

/* On-demand full native sensor resolution HW-JPEG buffers (freed when idle) */
static uint8_t *s_hires_in = NULL;
static size_t s_hires_in_cap = 0;
static uint8_t *s_hires_out = NULL;
static size_t s_hires_out_cap = 0;

/* Synchronous full-res photo capture request handled inside cam_capture_task */
static volatile bool s_photo_req = false;
static esp_err_t s_photo_err = ESP_FAIL;
static char s_photo_path_buf[96] = {0};

/* Async full-res MJPEG-AVI recorder state */
static FILE *s_rec_file = NULL;
static QueueHandle_t s_rec_queue = NULL;
static TaskHandle_t s_rec_task = NULL;
static char s_rec_path[96] = {0};
static int64_t s_rec_start_us = 0;
static uint16_t s_rec_enc_w = 0;
static uint16_t s_rec_enc_h = 0;
static uint32_t s_photo_idx = 0;
static uint32_t s_vid_idx = 0;

/* OV2710 hardware I2C/SCCB exposure & AGC gain (ISO) control (0x36 on BSP I2C bus) */
#define OV2710_I2C_ADDR    0x36
#define OV2710_REG_EXP_H   0x3500
#define OV2710_REG_EXP_M   0x3501
#define OV2710_REG_EXP_L   0x3502
#define OV2710_REG_AEC_MAN 0x3503 /* bit0=manual AEC(exposure), bit1=manual AGC(gain/ISO) */
#define OV2710_REG_GAIN_H  0x350A /* bit0 = 2x gain stage 5 */
#define OV2710_REG_GAIN_L  0x350B /* bits7:4 = 2x stages 1..4, bits3:0 = frac/16 */
#define OV2710_REG_VTS_H   0x380E
#define OV2710_REG_VTS_L   0x380F
#define OV2710_VTS_DEFAULT 1322

/* ISO steps: index 0 = AUTO, indices 1..6 = 1x, 2x, 4x, 8x, 16x, 32x analog gain */
static const uint16_t k_iso_steps[] = {0, 100, 200, 400, 800, 1600, 3200};
static const uint8_t  k_iso_reg_h[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01};
static const uint8_t  k_iso_reg_l[] = {0x00, 0x00, 0x10, 0x30, 0x70, 0xF0, 0xF0};
static const int k_iso_step_count = (int)(sizeof(k_iso_steps) / sizeof(k_iso_steps[0]));
static int s_iso_idx = 0; /* Default -> AUTO */

static const uint32_t k_exp_steps_us[] = {
       250,    /* 1/4000s */
       350,    /* 1/2800s */
       500,    /* 1/2000s */
       700,    /* 1/1400s */
      1000,    /* 1/1000s */
      1500,    /* 1/660s  */
      2000,    /* 1/500s  */
      3000,    /* 1/330s  */
      4000,    /* 1/250s  */
      6000,    /* 1/160s  */
      8000,    /* 1/125s  */
     11111,    /* 1/90s   */
     16667,    /* 1/60s   */
     22222,    /* 1/45s   */
     33333,    /* 1/30s   */
     40000,    /* 1/25s   */
     66667,    /* 1/15s   */
    125000,    /* 1/8s    */
    250000,    /* 1/4s    */
    500000,    /* 1/2s    */
};
static const int k_exp_step_count = (int)(sizeof(k_exp_steps_us) / sizeof(k_exp_steps_us[0]));
static int s_exp_idx = 12; /* Default index -> 1/60s (16667 us) */

static esp_err_t ov_write_reg(uint16_t reg, uint8_t val)
{
    if (!s_ov_i2c) return ESP_ERR_INVALID_STATE;
    uint8_t buf[3] = {(uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), val};
    return i2c_master_transmit(s_ov_i2c, buf, sizeof(buf), 50);
}

static esp_err_t ov_read_reg(uint16_t reg, uint8_t *val)
{
    if (!s_ov_i2c || !val) return ESP_ERR_INVALID_STATE;
    uint8_t addr[2] = {(uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF)};
    return i2c_master_transmit_receive(s_ov_i2c, addr, sizeof(addr), val, 1, 50);
}

static float ov_tline_us(void)
{
    return (s_st.sensor_h == 720) ? 26.666f : 30.222f;
}

static int find_nearest_exp_idx(uint32_t us)
{
    int best = 0;
    float log_u = logf((float)(us > 0 ? us : 1));
    float best_d = fabsf(log_u - logf((float)k_exp_steps_us[0]));
    for (int i = 1; i < k_exp_step_count; i++) {
        float d = fabsf(log_u - logf((float)k_exp_steps_us[i]));
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    return best;
}

static int find_nearest_iso_idx(uint16_t iso)
{
    int best = 1; /* Indices 1..k_iso_step_count-1 are manual ISO steps 100..3200 */
    float log_v = logf((float)(iso >= 100 ? iso : 100));
    float best_d = fabsf(log_v - logf((float)k_iso_steps[1]));
    for (int i = 2; i < k_iso_step_count; i++) {
        float d = fabsf(log_v - logf((float)k_iso_steps[i]));
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    return best;
}

static uint32_t ov_read_exposure_us_locked(void)
{
    uint8_t h = 0, m = 0, l = 0;
    if (ov_read_reg(OV2710_REG_EXP_H, &h) != ESP_OK ||
        ov_read_reg(OV2710_REG_EXP_M, &m) != ESP_OK ||
        ov_read_reg(OV2710_REG_EXP_L, &l) != ESP_OK) {
        return s_st.exposure_us;
    }
    uint32_t exp_reg = ((uint32_t)(h & 0x0F) << 16) | ((uint32_t)m << 8) | (uint32_t)l;
    float lines = (float)exp_reg / 16.0f;
    uint32_t us = (uint32_t)(lines * ov_tline_us() + 0.5f);
    return us > 100 ? us : 250;
}

static uint16_t ov_read_iso_locked(void)
{
    uint8_t gh = 0, gl = 0;
    if (ov_read_reg(OV2710_REG_GAIN_H, &gh) != ESP_OK ||
        ov_read_reg(OV2710_REG_GAIN_L, &gl) != ESP_OK) {
        return s_st.iso ? s_st.iso : 100;
    }
    float gain = ((float)(gl & 0x0F) / 16.0f + 1.0f) *
                 (float)(((gh >> 0) & 1) + 1) *
                 (float)(((gl >> 7) & 1) + 1) *
                 (float)(((gl >> 6) & 1) + 1) *
                 (float)(((gl >> 5) & 1) + 1) *
                 (float)(((gl >> 4) & 1) + 1);
    int iso = (int)(gain * 100.0f + 0.5f);
    if (iso < 100) iso = 100;
    if (iso > 6400) iso = 6400;
    return (uint16_t)iso;
}

static void ov_write_aec_agc_mode_locked(bool exp_man, bool iso_man)
{
    uint8_t mode = (uint8_t)((exp_man ? 0x01 : 0x00) | (iso_man ? 0x02 : 0x00));
    ov_write_reg(OV2710_REG_AEC_MAN, mode);
}

/* Freeze current hardware exposure in manual AEC mode without altering brightness */
static void ov_lock_current_exposure_locked(void)
{
    if (s_st.exp_manual) return;
    if (s_ov_i2c) {
        uint8_t h = 0, m = 0, l = 0;
        if (ov_read_reg(OV2710_REG_EXP_H, &h) == ESP_OK &&
            ov_read_reg(OV2710_REG_EXP_M, &m) == ESP_OK &&
            ov_read_reg(OV2710_REG_EXP_L, &l) == ESP_OK) {
            uint32_t exp_reg = ((uint32_t)(h & 0x0F) << 16) | ((uint32_t)m << 8) | (uint32_t)l;
            float lines = (float)exp_reg / 16.0f;
            uint32_t us = (uint32_t)(lines * ov_tline_us() + 0.5f);
            if (us < k_exp_steps_us[0]) us = k_exp_steps_us[0];
            s_st.exposure_us = us;
            s_exp_idx = find_nearest_exp_idx(us);
            ov_write_aec_agc_mode_locked(true, s_st.iso_manual);
            ov_write_reg(OV2710_REG_EXP_H, (uint8_t)(h & 0x0F));
            ov_write_reg(OV2710_REG_EXP_M, m);
            ov_write_reg(OV2710_REG_EXP_L, l);
        } else {
            ov_write_aec_agc_mode_locked(true, s_st.iso_manual);
        }
    }
    s_st.exp_manual = true;
}

/* Freeze current hardware ISO/gain in manual AGC mode without altering gain */
static void ov_lock_current_iso_locked(void)
{
    if (s_st.iso_manual) return;
    if (s_ov_i2c) {
        uint8_t gh = 0, gl = 0;
        if (ov_read_reg(OV2710_REG_GAIN_H, &gh) == ESP_OK &&
            ov_read_reg(OV2710_REG_GAIN_L, &gl) == ESP_OK) {
            float gain = ((float)(gl & 0x0F) / 16.0f + 1.0f) *
                         (float)(((gh >> 0) & 1) + 1) *
                         (float)(((gl >> 7) & 1) + 1) *
                         (float)(((gl >> 6) & 1) + 1) *
                         (float)(((gl >> 5) & 1) + 1) *
                         (float)(((gl >> 4) & 1) + 1);
            int iso = (int)(gain * 100.0f + 0.5f);
            if (iso < 100) iso = 100;
            if (iso > 6400) iso = 6400;
            s_st.iso = (uint16_t)iso;
            s_iso_idx = find_nearest_iso_idx(s_st.iso);
            ov_write_aec_agc_mode_locked(s_st.exp_manual, true);
            ov_write_reg(OV2710_REG_GAIN_H, gh);
            ov_write_reg(OV2710_REG_GAIN_L, gl);
        } else {
            ov_write_aec_agc_mode_locked(s_st.exp_manual, true);
        }
    }
    s_st.iso_manual = true;
}

static void ov_apply_manual_exposure(uint32_t us)
{
    if (!s_i2c_lock) return;
    xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
    /* Changing exposure must never change ISO: lock current ISO first if not yet manual */
    ov_lock_current_iso_locked();
    if (s_ov_i2c) {
        float tline = ov_tline_us();
        uint32_t lines = (uint32_t)((float)us / tline + 0.5f);
        if (lines < 4) lines = 4;
        if (lines > 18000) lines = 18000;
        uint32_t vts = (lines + 12 > OV2710_VTS_DEFAULT) ? (lines + 12) : OV2710_VTS_DEFAULT;
        if (vts > 0x7FFF) vts = 0x7FFF;
        uint32_t exp_reg = lines << 4;

        ov_write_reg(OV2710_REG_VTS_H, (uint8_t)((vts >> 8) & 0xFF));
        ov_write_reg(OV2710_REG_VTS_L, (uint8_t)(vts & 0xFF));
        ov_write_aec_agc_mode_locked(true, true);
        ov_write_reg(OV2710_REG_EXP_H, (uint8_t)((exp_reg >> 16) & 0x0F));
        ov_write_reg(OV2710_REG_EXP_M, (uint8_t)((exp_reg >> 8) & 0xFF));
        ov_write_reg(OV2710_REG_EXP_L, (uint8_t)(exp_reg & 0xFF));
    }
    s_st.exposure_us = us;
    s_st.exp_manual = true;
    xSemaphoreGive(s_i2c_lock);
}

static void ov_apply_iso(bool manual, int step_idx)
{
    if (!s_i2c_lock) return;
    xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
    if (manual) {
        /* Changing ISO must never change exposure: lock current exposure first if not yet manual */
        ov_lock_current_exposure_locked();
        s_st.iso_manual = true;
        if (s_ov_i2c) {
            ov_write_aec_agc_mode_locked(true, true);
            if (step_idx >= 1 && step_idx < k_iso_step_count) {
                ov_write_reg(OV2710_REG_GAIN_H, k_iso_reg_h[step_idx]);
                ov_write_reg(OV2710_REG_GAIN_L, k_iso_reg_l[step_idx]);
                s_st.iso = k_iso_steps[step_idx];
            } else {
                s_st.iso = ov_read_iso_locked();
            }
        } else {
            s_st.iso = (step_idx >= 1 && step_idx < k_iso_step_count) ? k_iso_steps[step_idx] : 100;
        }
    } else {
        s_st.iso_manual = false;
        if (s_ov_i2c) {
            ov_write_aec_agc_mode_locked(s_st.exp_manual, false);
            s_st.iso = ov_read_iso_locked();
        } else {
            s_st.iso = 100;
        }
    }
    xSemaphoreGive(s_i2c_lock);
}

/* Startup only: let both AEC & AGC converge before locking both as manual */
static void ov_enable_auto_both(void)
{
    if (!s_i2c_lock) return;
    xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
    if (s_ov_i2c) {
        ov_write_reg(OV2710_REG_VTS_H, (uint8_t)((OV2710_VTS_DEFAULT >> 8) & 0xFF));
        ov_write_reg(OV2710_REG_VTS_L, (uint8_t)(OV2710_VTS_DEFAULT & 0xFF));
        ov_write_aec_agc_mode_locked(false, false);
    }
    s_st.exp_manual = false;
    s_st.iso_manual = false;
    xSemaphoreGive(s_i2c_lock);
}

/* Auto-optimize exposure ONLY: keep ISO locked so ISO does not change */
static void ov_enable_auto_aec_only(void)
{
    if (!s_i2c_lock) return;
    xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
    ov_lock_current_iso_locked();
    if (s_ov_i2c) {
        ov_write_reg(OV2710_REG_VTS_H, (uint8_t)((OV2710_VTS_DEFAULT >> 8) & 0xFF));
        ov_write_reg(OV2710_REG_VTS_L, (uint8_t)(OV2710_VTS_DEFAULT & 0xFF));
        ov_write_aec_agc_mode_locked(false, true);
    }
    s_st.exp_manual = false;
    xSemaphoreGive(s_i2c_lock);
}

/* Auto-optimize ISO ONLY: keep exposure locked so exposure does not change */
static void ov_enable_auto_agc_only(void)
{
    if (!s_i2c_lock) return;
    xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
    ov_lock_current_exposure_locked();
    if (s_ov_i2c) {
        ov_write_aec_agc_mode_locked(true, false);
    }
    s_st.iso_manual = false;
    xSemaphoreGive(s_i2c_lock);
}

static void measure_frame_luma(const uint16_t *fb, uint16_t w, uint16_t h,
                               float *out_mean_y, float *out_hi_pct)
{
    /* Compute scene mean luminance + clipped highlight ratio on center-weighted 320x240 frame */
    uint64_t sum_y = 0;
    uint32_t cnt = 0, hi_clip = 0;
    for (uint16_t y = 20; y < h - 20; y += 2) {
        const uint16_t *row = fb + (size_t)y * w;
        for (uint16_t x = 40; x < w - 40; x += 2) {
            uint16_t p = row[x];
            int r = (p >> 8) & 0xF8;
            int g = (p >> 3) & 0xFC;
            int b = (p << 3) & 0xF8;
            int luma = (r * 77 + g * 150 + b * 29) >> 8;
            sum_y += (uint64_t)luma;
            if (luma >= 242) hi_clip++;
            cnt++;
        }
    }
    *out_mean_y = cnt > 0 ? (float)sum_y / (float)cnt : 120.0f;
    *out_hi_pct = cnt > 0 ? (100.0f * (float)hi_clip / (float)cnt) : 0.0f;
}

static void evaluate_frame_exposure_optimum(const uint16_t *fb, uint16_t w, uint16_t h,
                                            bool lock_converged_iso)
{
    float mean_y = 120.0f, hi_pct = 0.0f;
    measure_frame_luma(fb, w, h, &mean_y, &hi_pct);

    uint32_t cur_us = s_st.exposure_us;
    uint16_t cur_iso = s_st.iso ? s_st.iso : 100;
    if (s_i2c_lock) {
        xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
        if (s_ov_i2c) {
            cur_us = ov_read_exposure_us_locked();
            if (lock_converged_iso) cur_iso = ov_read_iso_locked();
        }
        xSemaphoreGive(s_i2c_lock);
    }

    /* Evaluate optimal exposure targeting balanced mid-tone luminance (~118) without blown highlights */
    float corr = 118.0f / (mean_y > 16.0f ? mean_y : 16.0f);
    if (hi_pct > 5.0f) corr *= 0.72f;
    else if (hi_pct > 2.5f) corr *= 0.85f;

    if (lock_converged_iso) {
        /* Startup: snap & lock converged ISO as manual, compensating exposure for snap ratio */
        s_iso_idx = find_nearest_iso_idx(cur_iso);
        uint16_t snapped_iso = k_iso_steps[s_iso_idx];
        corr *= (float)cur_iso / (float)snapped_iso;
        ov_apply_iso(true, s_iso_idx);
        s_st.iso_evaluating = false;
    }

    if (corr < 0.45f) corr = 0.45f;
    if (corr > 2.20f) corr = 2.20f;

    uint32_t opt_us = (uint32_t)((float)cur_us * corr + 0.5f);
    if (opt_us < k_exp_steps_us[0]) opt_us = k_exp_steps_us[0];
    if (opt_us > k_exp_steps_us[k_exp_step_count - 1]) opt_us = k_exp_steps_us[k_exp_step_count - 1];

    s_exp_idx = find_nearest_exp_idx(opt_us);
    uint32_t snapped_us = k_exp_steps_us[s_exp_idx];
    /* Take optimized exposure and lock it as manually set (exp_manual stays true) */
    ov_apply_manual_exposure(snapped_us);
    s_st.exp_evaluating = false;
    ESP_LOGI(TAG, "Auto-evaluated optimum exposure (MAN): meanY=%.1f hi=%.1f%% cur=%luus -> opt=%luus (ISO=%u MAN)",
             mean_y, hi_pct, (unsigned long)cur_us, (unsigned long)snapped_us, (unsigned)s_st.iso);
}

static void evaluate_frame_iso_optimum(const uint16_t *fb, uint16_t w, uint16_t h)
{
    float mean_y = 120.0f, hi_pct = 0.0f;
    measure_frame_luma(fb, w, h, &mean_y, &hi_pct);

    uint16_t cur_iso = s_st.iso ? s_st.iso : 100;
    if (s_i2c_lock) {
        xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
        if (s_ov_i2c) cur_iso = ov_read_iso_locked();
        xSemaphoreGive(s_i2c_lock);
    }

    /* Evaluate optimal ISO targeting balanced mid-tone luminance (~118) with exposure fixed */
    float corr = 118.0f / (mean_y > 16.0f ? mean_y : 16.0f);
    if (hi_pct > 5.0f) corr *= 0.72f;
    else if (hi_pct > 2.5f) corr *= 0.85f;
    if (corr < 0.45f) corr = 0.45f;
    if (corr > 2.20f) corr = 2.20f;

    int opt_iso = (int)((float)cur_iso * corr + 0.5f);
    if (opt_iso < 100) opt_iso = 100;
    if (opt_iso > 3200) opt_iso = 3200;

    s_iso_idx = find_nearest_iso_idx((uint16_t)opt_iso);
    uint16_t snapped_iso = k_iso_steps[s_iso_idx];
    /* Take optimized ISO and lock it as manually set (iso_manual = true, exposure untouched) */
    ov_apply_iso(true, s_iso_idx);
    s_st.iso_evaluating = false;
    ESP_LOGI(TAG, "Auto-evaluated optimum ISO (MAN): meanY=%.1f hi=%.1f%% cur=%u -> opt=%u (exp=%luus MAN)",
             mean_y, hi_pct, (unsigned)cur_iso, (unsigned)snapped_iso, (unsigned long)s_st.exposure_us);
}

static esp_err_t init_hw_jpeg(void)
{
    if (s_jpg_enc) return ESP_OK;
    jpeg_encode_engine_cfg_t cfg = {
        .intr_priority = 0,
        .timeout_ms = 200,
    };
    esp_err_t err = jpeg_new_encoder_engine(&cfg, &s_jpg_enc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "jpeg_new_encoder_engine: %s", esp_err_to_name(err));
        return err;
    }
    size_t in_bytes = MAIX_CAM_W * MAIX_CAM_H * 2;
    jpeg_encode_memory_alloc_cfg_t in_cfg = {.buffer_direction = JPEG_ENC_ALLOC_INPUT_BUFFER};
    s_jpg_in = (uint8_t *)jpeg_alloc_encoder_mem(in_bytes, &in_cfg, &s_jpg_in_cap);

    jpeg_encode_memory_alloc_cfg_t out_cfg = {.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER};
    s_jpg_out = (uint8_t *)jpeg_alloc_encoder_mem(CAM_JPEG_MAX_BYTES, &out_cfg, &s_jpg_out_cap);

    s_latest_jpg = (uint8_t *)heap_caps_malloc(CAM_JPEG_MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_jpg_in || !s_jpg_out || !s_latest_jpg) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

static bool ensure_hires_jpeg_bufs(uint16_t w, uint16_t h)
{
    size_t need_in = (size_t)w * (size_t)h * 2;
    if (s_hires_in && s_hires_in_cap < need_in) {
        free(s_hires_in);
        s_hires_in = NULL;
        s_hires_in_cap = 0;
    }
    if (!s_hires_in) {
        jpeg_encode_memory_alloc_cfg_t in_cfg = {.buffer_direction = JPEG_ENC_ALLOC_INPUT_BUFFER};
        s_hires_in = (uint8_t *)jpeg_alloc_encoder_mem(need_in, &in_cfg, &s_hires_in_cap);
    }
    if (!s_hires_out) {
        jpeg_encode_memory_alloc_cfg_t out_cfg = {.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER};
        s_hires_out = (uint8_t *)jpeg_alloc_encoder_mem(CAM_HIRES_JPG_MAX, &out_cfg, &s_hires_out_cap);
    }
    return (s_hires_in != NULL && s_hires_out != NULL && s_hires_in_cap >= need_in);
}

static void free_hires_jpeg_bufs(void)
{
    if (s_hires_in) {
        free(s_hires_in);
        s_hires_in = NULL;
        s_hires_in_cap = 0;
    }
    if (s_hires_out) {
        free(s_hires_out);
        s_hires_out = NULL;
        s_hires_out_cap = 0;
    }
    maix_filter_release_hires_scratch();
}

static void next_media_path(bool is_video, char *out, size_t cap)
{
    struct stat st;
    const char *dir = maix_hw_sd_mounted()
                          ? (is_video ? MAIX_SD_ROOT "/recordings" : MAIX_SD_ROOT "/captures")
                          : MAIX_SPIFFS_ROOT;
    uint32_t *idx = is_video ? &s_vid_idx : &s_photo_idx;
    for (int tries = 0; tries < 9999; tries++) {
        (*idx)++;
        if (is_video) {
            snprintf(out, cap, "%s/vid_%04lu.avi", dir, (unsigned long)(*idx));
        } else {
            snprintf(out, cap, "%s/img_%04lu.jpg", dir, (unsigned long)(*idx));
        }
        if (stat(out, &st) != 0) break;
    }
}

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static void put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static void build_avi_header(uint8_t hdr[CAM_AVI_HDR_SIZE], uint16_t w, uint16_t h,
                             uint32_t total_frames, uint32_t us_per_frame,
                             uint32_t max_frame_bytes, uint32_t movi_payload_bytes)
{
    memset(hdr, 0, CAM_AVI_HDR_SIZE);
    if (us_per_frame < 10000) us_per_frame = 33333;
    if (us_per_frame > 1000000) us_per_frame = 1000000;
    uint32_t fps_milli = (uint32_t)(1000000000ULL / us_per_frame);
    if (fps_milli < 1000) fps_milli = 1000;
    uint32_t idx1_bytes = total_frames * 16;
    uint32_t movi_size = 4 + movi_payload_bytes;
    uint32_t riff_size = (CAM_AVI_HDR_SIZE - 8) + movi_payload_bytes + 8 + idx1_bytes;
    uint32_t max_bps = (uint32_t)(((uint64_t)(max_frame_bytes ? max_frame_bytes : 200000) * fps_milli) / 1000ULL);

    /* RIFF AVI */
    memcpy(hdr + 0, "RIFF", 4);
    put_u32_le(hdr + 4, riff_size);
    memcpy(hdr + 8, "AVI ", 4);

    /* LIST hdrl (size = 192) */
    memcpy(hdr + 12, "LIST", 4);
    put_u32_le(hdr + 16, 192);
    memcpy(hdr + 20, "hdrl", 4);

    /* avih (56 bytes at offset 32..87) */
    memcpy(hdr + 24, "avih", 4);
    put_u32_le(hdr + 28, 56);
    put_u32_le(hdr + 32, us_per_frame);      /* dwMicroSecPerFrame */
    put_u32_le(hdr + 36, max_bps);           /* dwMaxBytesPerSec */
    put_u32_le(hdr + 40, 0);                 /* dwPaddingGranularity */
    put_u32_le(hdr + 44, 0x00000010);        /* dwFlags: AVIF_HASINDEX */
    put_u32_le(hdr + 48, total_frames);      /* dwTotalFrames */
    put_u32_le(hdr + 52, 0);                 /* dwInitialFrames */
    put_u32_le(hdr + 56, 1);                 /* dwStreams */
    put_u32_le(hdr + 60, max_frame_bytes ? max_frame_bytes : 262144); /* dwSuggestedBufferSize */
    put_u32_le(hdr + 64, w);                 /* dwWidth */
    put_u32_le(hdr + 68, h);                 /* dwHeight */

    /* LIST strl (size = 116 at offset 88..211) */
    memcpy(hdr + 88, "LIST", 4);
    put_u32_le(hdr + 92, 116);
    memcpy(hdr + 96, "strl", 4);

    /* strh (56 bytes at offset 108..163) */
    memcpy(hdr + 100, "strh", 4);
    put_u32_le(hdr + 104, 56);
    memcpy(hdr + 108, "vids", 4);            /* fccType */
    memcpy(hdr + 112, "MJPG", 4);            /* fccHandler */
    put_u32_le(hdr + 128, 1000);             /* dwScale */
    put_u32_le(hdr + 132, fps_milli);        /* dwRate */
    put_u32_le(hdr + 140, total_frames);     /* dwLength */
    put_u32_le(hdr + 144, max_frame_bytes ? max_frame_bytes : 262144); /* dwSuggestedBufferSize */
    put_u32_le(hdr + 148, 0xFFFFFFFF);       /* dwQuality (default) */
    put_u16_le(hdr + 160, w);                /* rcFrame.right */
    put_u16_le(hdr + 162, h);                /* rcFrame.bottom */

    /* strf BITMAPINFOHEADER (40 bytes at offset 172..211) */
    memcpy(hdr + 164, "strf", 4);
    put_u32_le(hdr + 168, 40);
    put_u32_le(hdr + 172, 40);               /* biSize */
    put_u32_le(hdr + 176, w);                /* biWidth */
    put_u32_le(hdr + 180, h);                /* biHeight */
    put_u16_le(hdr + 184, 1);                /* biPlanes */
    put_u16_le(hdr + 186, 24);               /* biBitCount */
    memcpy(hdr + 188, "MJPG", 4);            /* biCompression */
    put_u32_le(hdr + 192, (uint32_t)w * (uint32_t)h * 3); /* biSizeImage */

    /* LIST movi (offset 212..223) */
    memcpy(hdr + 212, "LIST", 4);
    put_u32_le(hdr + 216, movi_size);
    memcpy(hdr + 220, "movi", 4);
}

static void rec_writer_task(void *arg)
{
    (void)arg;
    uint32_t *frame_sizes = NULL;
    uint32_t cap_frames = 0;
    uint32_t num_frames = 0;
    uint32_t movi_bytes = 0;
    uint32_t max_frame_bytes = 0;
    bool write_err = false;

    /* 1. Drain frames while recording; stop sentinel has pkt.data == NULL */
    bool stopping = false;
    uint32_t flush_total = 0;
    uint32_t flush_done = 0;

    while (1) {
        rec_pkt_t pkt = {0};
        if (xQueueReceive(s_rec_queue, &pkt, pdMS_TO_TICKS(100)) != pdTRUE) {
            if (!s_st.recording && !stopping) {
                /* Safety: if stop was requested and queue is empty */
                stopping = true;
                break;
            }
            continue;
        }
        if (pkt.data == NULL) {
            /* Stop sentinel received; flush any remaining items already queued */
            stopping = true;
            flush_total = (uint32_t)uxQueueMessagesWaiting(s_rec_queue);
            if (flush_total == 0) break;
            continue;
        }

        if (!write_err && s_rec_file) {
            if (num_frames >= cap_frames) {
                uint32_t new_cap = cap_frames ? (cap_frames * 2) : 512;
                uint32_t *nf = (uint32_t *)heap_caps_realloc(frame_sizes, (size_t)new_cap * sizeof(uint32_t),
                                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (nf) {
                    frame_sizes = nf;
                    cap_frames = new_cap;
                }
            }
            uint8_t chdr[8];
            memcpy(chdr, "00dc", 4);
            put_u32_le(chdr + 4, pkt.len);
            bool pad = (pkt.len & 1u) != 0;
            uint8_t zero = 0;
            if (fwrite(chdr, 1, 8, s_rec_file) != 8 ||
                fwrite(pkt.data, 1, pkt.len, s_rec_file) != pkt.len ||
                (pad && fwrite(&zero, 1, 1, s_rec_file) != 1)) {
                write_err = true;
                ESP_LOGE(TAG, "Movie SD write failed at frame %lu", (unsigned long)num_frames);
            } else {
                if (num_frames < cap_frames) frame_sizes[num_frames] = pkt.len;
                num_frames++;
                s_st.rec_frames = num_frames;
                movi_bytes += 8 + pkt.len + (pad ? 1 : 0);
                if (pkt.len > max_frame_bytes) max_frame_bytes = pkt.len;
            }
        }
        free(pkt.data);

        if (stopping) {
            flush_done++;
            if (flush_total > 0) {
                uint32_t pct = 5 + (flush_done * 50) / flush_total;
                if (pct > 55) pct = 55;
                s_st.save_progress = (uint8_t)pct;
            }
            if (uxQueueMessagesWaiting(s_rec_queue) == 0) break;
        }
    }

    /* Drain any leftover packets safely */
    rec_pkt_t leftover;
    while (xQueueReceive(s_rec_queue, &leftover, 0) == pdTRUE) {
        if (leftover.data) free(leftover.data);
    }

    /* 2. Finalize AVI with smooth progress updates */
    s_st.saving_movie = true;
    if (s_st.save_progress < 35) {
        snprintf(s_st.save_stage, sizeof(s_st.save_stage), "Flushing frames...");
        s_st.save_progress = 35;
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    if (s_rec_file && !write_err && num_frames > 0) {
        /* Phase 2 (55% -> 85%): Write idx1 seek index */
        snprintf(s_st.save_stage, sizeof(s_st.save_stage), "Writing index...");
        s_st.save_progress = 55;
        vTaskDelay(pdMS_TO_TICKS(60));

        uint8_t idx_hdr[8];
        memcpy(idx_hdr, "idx1", 4);
        put_u32_le(idx_hdr + 4, num_frames * 16);
        if (fwrite(idx_hdr, 1, 8, s_rec_file) != 8) write_err = true;

        uint8_t batch[16 * 16];
        uint32_t offset = 4; /* Relative to 'movi' fourcc */
        uint32_t idx_count = (num_frames < cap_frames) ? num_frames : cap_frames;
        for (uint32_t i = 0; i < idx_count && !write_err; ) {
            uint32_t n = idx_count - i;
            if (n > 16) n = 16;
            for (uint32_t j = 0; j < n; j++) {
                uint32_t sz = frame_sizes[i + j];
                uint8_t *e = batch + j * 16;
                memcpy(e + 0, "00dc", 4);
                put_u32_le(e + 4, 0x00000010); /* AVIIF_KEYFRAME */
                put_u32_le(e + 8, offset);
                put_u32_le(e + 12, sz);
                offset += 8 + sz + (sz & 1u);
            }
            if (fwrite(batch, 1, n * 16, s_rec_file) != n * 16) {
                write_err = true;
                break;
            }
            i += n;
            s_st.save_progress = (uint8_t)(55 + (i * 30) / (idx_count ? idx_count : 1));
        }

        /* Phase 3 (85% -> 94%): Patch finalized RIFF/AVI header with actual FPS & sizes */
        if (!write_err) {
            snprintf(s_st.save_stage, sizeof(s_st.save_stage), "Finalizing AVI...");
            s_st.save_progress = 85;
            vTaskDelay(pdMS_TO_TICKS(60));

            int64_t elapsed_us = esp_timer_get_time() - s_rec_start_us;
            uint32_t us_per_frame = (elapsed_us > 100000 && num_frames > 0)
                                        ? (uint32_t)(elapsed_us / num_frames)
                                        : 66667;
            uint8_t hdr[CAM_AVI_HDR_SIZE];
            build_avi_header(hdr, s_rec_enc_w, s_rec_enc_h, num_frames, us_per_frame, max_frame_bytes, movi_bytes);
            if (fseek(s_rec_file, 0, SEEK_SET) != 0 || fwrite(hdr, 1, CAM_AVI_HDR_SIZE, s_rec_file) != CAM_AVI_HDR_SIZE) {
                write_err = true;
            }
        }

        /* Phase 4 (94% -> 100%): Flush & fsync to SD card */
        snprintf(s_st.save_stage, sizeof(s_st.save_stage), "Syncing SD...");
        s_st.save_progress = 94;
        fflush(s_rec_file);
        fsync(fileno(s_rec_file));
        fclose(s_rec_file);
        s_rec_file = NULL;
    } else {
        if (s_rec_file) {
            fclose(s_rec_file);
            s_rec_file = NULL;
        }
        if (num_frames == 0 || write_err) {
            remove(s_rec_path);
        }
    }

    if (frame_sizes) free(frame_sizes);

    if (xSemaphoreTake(s_jpg_lock, pdMS_TO_TICKS(500)) == pdTRUE) {
        if (!s_st.recording && !s_photo_req) {
            free_hires_jpeg_bufs();
        }
        xSemaphoreGive(s_jpg_lock);
    }

    if (write_err || num_frames == 0) {
        snprintf(s_st.save_stage, sizeof(s_st.save_stage), num_frames == 0 ? "No frames!" : "Save failed!");
        s_st.save_progress = 100;
        ESP_LOGW(TAG, "Movie save ended with error/0 frames (%s)", s_rec_path);
    } else {
        snprintf(s_st.save_stage, sizeof(s_st.save_stage), "Saved %ux%u!", (unsigned)s_rec_enc_w, (unsigned)s_rec_enc_h);
        s_st.save_progress = 100;
        ESP_LOGI(TAG, "Saved movie %s (%ux%u, %lu frames, %lu KB)",
                 s_rec_path, (unsigned)s_rec_enc_w, (unsigned)s_rec_enc_h,
                 (unsigned long)num_frames, (unsigned long)((movi_bytes + CAM_AVI_HDR_SIZE) / 1024));
    }

    /* Hold 100% progress bar briefly so the user clearly sees completion */
    vTaskDelay(pdMS_TO_TICKS(650));

    xSemaphoreTake(s_rec_lock, portMAX_DELAY);
    if (s_rec_queue) {
        vQueueDelete(s_rec_queue);
        s_rec_queue = NULL;
    }
    s_rec_task = NULL;
    s_st.saving_movie = false;
    s_st.save_progress = 0;
    s_st.save_stage[0] = '\0';
    xSemaphoreGive(s_rec_lock);

    vTaskDelete(NULL);
}

static inline int clamp_cam(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Precomputed 32-phase Catmull-Rom cubic weights in Q8 (-0.5 tension) */
static int16_t s_cubic_lut[32][4];
static bool s_cubic_lut_ready = false;

static void init_cubic_lut(void)
{
    if (s_cubic_lut_ready) return;
    for (int i = 0; i < 32; i++) {
        float t = (float)i / 32.0f;
        float t2 = t * t;
        float t3 = t2 * t;
        float w0 = -0.5f * t3 + t2 - 0.5f * t;
        float w1 =  1.5f * t3 - 2.5f * t2 + 1.0f;
        float w2 = -1.5f * t3 + 2.0f * t2 + 0.5f * t;
        float w3 =  0.5f * t3 - 0.5f * t2;
        s_cubic_lut[i][0] = (int16_t)lrintf(w0 * 256.0f);
        s_cubic_lut[i][1] = (int16_t)lrintf(w1 * 256.0f);
        s_cubic_lut[i][2] = (int16_t)lrintf(w2 * 256.0f);
        s_cubic_lut[i][3] = (int16_t)lrintf(w3 * 256.0f);
    }
    s_cubic_lut_ready = true;
}

/* Step 2 HQ post-pass: edge-directed residual super-resolution with anti-ringing clamp */
static void apply_hq_edge_residual_sr(uint16_t *fb, uint16_t w, uint16_t h)
{
    if (!fb || w < 3 || h < 3 || w > 2048) return;

    static uint16_t prev_row[2048];
    static uint16_t curr_row[2048];
    memcpy(prev_row, fb, (size_t)w * sizeof(uint16_t));
    memcpy(curr_row, fb + w, (size_t)w * sizeof(uint16_t));

    for (uint16_t y = 1; y < h - 1; y++) {
        const uint16_t *next_row = fb + (size_t)(y + 1) * w;
        uint16_t *out = fb + (size_t)y * w;

        for (uint16_t x = 1; x < w - 1; x++) {
            uint16_t p00 = prev_row[x - 1], p01 = prev_row[x], p02 = prev_row[x + 1];
            uint16_t p10 = curr_row[x - 1], p11 = curr_row[x], p12 = curr_row[x + 1];
            uint16_t p20 = next_row[x - 1], p21 = next_row[x], p22 = next_row[x + 1];

            /* Fast luma approximation in 0..252 from green channel */
            int y00 = ((p00 >> 3) & 0xFC), y01 = ((p01 >> 3) & 0xFC), y02 = ((p02 >> 3) & 0xFC);
            int y10 = ((p10 >> 3) & 0xFC),                            y12 = ((p12 >> 3) & 0xFC);
            int y20 = ((p20 >> 3) & 0xFC), y21 = ((p21 >> 3) & 0xFC), y22 = ((p22 >> 3) & 0xFC);

            /* Directional gradients (horizontal, vertical, diagonals) */
            int gh  = abs(y12 - y10);
            int gv  = abs(y21 - y01);
            int gd1 = abs(y22 - y00);
            int gd2 = abs(y20 - y02);
            int gmax = gh;
            if (gv > gmax) gmax = gv;
            if (gd1 > gmax) gmax = gd1;
            if (gd2 > gmax) gmax = gd2;

            /* Soft noise gate: leave flat areas clean */
            if (gmax < 10) continue;

            /* Anisotropic neighbor prediction along the dominant edge tangent */
            int cr = (p11 >> 11) & 0x1F;
            int cg = (p11 >> 5)  & 0x3F;
            int cb =  p11        & 0x1F;

            /* Weighted 4+4 neighbor average */
            int lr_r = (((p10 >> 11) & 0x1F) + ((p12 >> 11) & 0x1F));
            int ud_r = (((p01 >> 11) & 0x1F) + ((p21 >> 11) & 0x1F));
            int lr_g = (((p10 >> 5) & 0x3F)  + ((p12 >> 5) & 0x3F));
            int ud_g = (((p01 >> 5) & 0x3F)  + ((p21 >> 5) & 0x3F));
            int lr_b = ((p10 & 0x1F)         + (p12 & 0x1F));
            int ud_b = ((p01 & 0x1F)         + (p21 & 0x1F));

            /* Bias prediction perpendicular to the sharpest edge to reconstruct crisp contours */
            int pred_r, pred_g, pred_b;
            if (gh > gv + 8) {
                pred_r = (lr_r * 3 + ud_r + 4) >> 3;
                pred_g = (lr_g * 3 + ud_g + 4) >> 3;
                pred_b = (lr_b * 3 + ud_b + 4) >> 3;
            } else if (gv > gh + 8) {
                pred_r = (ud_r * 3 + lr_r + 4) >> 3;
                pred_g = (ud_g * 3 + lr_g + 4) >> 3;
                pred_b = (ud_b * 3 + lr_b + 4) >> 3;
            } else {
                pred_r = (lr_r + ud_r + 2) >> 2;
                pred_g = (lr_g + ud_g + 2) >> 2;
                pred_b = (lr_b + ud_b + 2) >> 2;
            }

            /* Adaptive residual gain (0.5x..1.0x based on gradient strength) */
            int gain = (gmax > 48) ? 3 : 2; /* in Q2 (0.75 or 0.50) */
            int nr = cr + (((cr - pred_r) * gain) >> 2);
            int ng = cg + (((cg - pred_g) * gain) >> 2);
            int nb = cb + (((cb - pred_b) * gain) >> 2);

            /* Anti-ringing clamp against local 4-neighbor envelope + slight overshoot */
            int r_lo = cr, r_hi = cr, g_lo = cg, g_hi = cg, b_lo = cb, b_hi = cb;
            uint16_t nb4[4] = {p10, p12, p01, p21};
            for (int k = 0; k < 4; k++) {
                int tr = (nb4[k] >> 11) & 0x1F;
                int tg = (nb4[k] >> 5)  & 0x3F;
                int tb =  nb4[k]        & 0x1F;
                if (tr < r_lo) r_lo = tr;
                if (tr > r_hi) r_hi = tr;
                if (tg < g_lo) g_lo = tg;
                if (tg > g_hi) g_hi = tg;
                if (tb < b_lo) b_lo = tb;
                if (tb > b_hi) b_hi = tb;
            }
            nr = clamp_cam(nr, clamp_cam(r_lo - 2, 0, 31), clamp_cam(r_hi + 2, 0, 31));
            ng = clamp_cam(ng, clamp_cam(g_lo - 4, 0, 63), clamp_cam(g_hi + 4, 0, 63));
            nb = clamp_cam(nb, clamp_cam(b_lo - 2, 0, 31), clamp_cam(b_hi + 2, 0, 31));

            out[x] = (uint16_t)((nr << 11) | (ng << 5) | nb);
        }

        memcpy(prev_row, curr_row, (size_t)w * sizeof(uint16_t));
        memcpy(curr_row, next_row, (size_t)w * sizeof(uint16_t));
        if (w > 640 && (y & 63) == 63) vTaskDelay(1);
    }
}

static void crop_scale_rgb565(const uint16_t *src, uint16_t sw, uint16_t sh,
                              uint16_t *dst, uint16_t dw, uint16_t dh,
                              float zoom, maix_cam_sr_mode_t sr_mode, bool hflip, bool vflip)
{
    if (zoom < 1.0f) zoom = 1.0f;
    if (zoom > 20.0f) zoom = 20.0f;

    /* Aspect-preserving center crop */
    float src_aspect = (float)sw / (float)sh;
    float dst_aspect = (float)dw / (float)dh;
    float cw = (float)sw;
    float ch = (float)sh;
    if (src_aspect > dst_aspect) {
        cw = ch * dst_aspect;
    } else {
        ch = cw / dst_aspect;
    }
    cw /= zoom;
    ch /= zoom;
    if (cw < 8.0f) cw = 8.0f;
    if (ch < 6.0f) ch = 6.0f;

    /* Q16 fixed-point crop origin and step for sub-pixel accuracy up to 20x zoom */
    float fx0 = ((float)sw - cw) * 0.5f;
    float fy0 = ((float)sh - ch) * 0.5f;
    int32_t base_x = (int32_t)(fx0 * 65536.0f);
    int32_t base_y = (int32_t)(fy0 * 65536.0f);
    int32_t step_x = (int32_t)((cw * 65536.0f) / (float)dw);
    int32_t step_y = (int32_t)((ch * 65536.0f) / (float)dh);

    /* Only activate AI resolution enhancement when actually zooming in (> 1.01x) */
    bool enhance = (zoom > 1.01f) && (sr_mode != MAIX_CAM_SR_NONE);

    if (enhance && sr_mode == MAIX_CAM_SR_HQ) {
        /* Step 2 (HQ): 4x4 Catmull-Rom bicubic upscaling + edge-directed residual SR */
        init_cubic_lut();

        for (uint16_t y = 0; y < dh; y++) {
            uint16_t dy = vflip ? (uint16_t)(dh - 1 - y) : y;
            int32_t fy_fp = base_y + (int32_t)dy * step_y;
            int sy = fy_fp >> 16;
            int py = (fy_fp >> 11) & 31;
            const int16_t *wy = s_cubic_lut[py];

            const uint16_t *rows[4];
            for (int j = 0; j < 4; j++) {
                int r_idx = clamp_cam(sy + j - 1, 0, (int)sh - 1);
                rows[j] = src + (size_t)r_idx * sw;
            }
            uint16_t *drow = dst + (size_t)y * dw;

            for (uint16_t x = 0; x < dw; x++) {
                uint16_t dx = hflip ? (uint16_t)(dw - 1 - x) : x;
                int32_t fx_fp = base_x + (int32_t)dx * step_x;
                int sx = fx_fp >> 16;
                int px = (fx_fp >> 11) & 31;
                const int16_t *wx = s_cubic_lut[px];

                int sx_idx[4];
                for (int i = 0; i < 4; i++) {
                    sx_idx[i] = clamp_cam(sx + i - 1, 0, (int)sw - 1);
                }

                int acc_r = 0, acc_g = 0, acc_b = 0;
                for (int j = 0; j < 4; j++) {
                    const uint16_t *rptr = rows[j];
                    int rr = 0, rg = 0, rb = 0;
                    for (int i = 0; i < 4; i++) {
                        uint16_t p = rptr[sx_idx[i]];
                        int w = wx[i];
                        rr += ((p >> 11) & 0x1F) * w;
                        rg += ((p >> 5)  & 0x3F) * w;
                        rb += (p         & 0x1F) * w;
                    }
                    int wj = wy[j];
                    acc_r += (rr >> 8) * wj;
                    acc_g += (rg >> 8) * wj;
                    acc_b += (rb >> 8) * wj;
                }

                int or_ = clamp_cam((acc_r + 128) >> 8, 0, 31);
                int og  = clamp_cam((acc_g + 128) >> 8, 0, 63);
                int ob  = clamp_cam((acc_b + 128) >> 8, 0, 31);
                drow[x] = (uint16_t)((or_ << 11) | (og << 5) | ob);
            }
            if (dw > 640 && (y & 63) == 63) vTaskDelay(1);
        }
        apply_hq_edge_residual_sr(dst, dw, dh);
        return;
    }

    if (enhance && sr_mode == MAIX_CAM_SR_FAST) {
        /* Step 1 (FAST): Fixed-point bilinear upscaling + inline 1D edge detail boost (~1ms) */
        for (uint16_t y = 0; y < dh; y++) {
            uint16_t dy = vflip ? (uint16_t)(dh - 1 - y) : y;
            int32_t fy_fp = base_y + (int32_t)dy * step_y;
            int sy0 = clamp_cam(fy_fp >> 16, 0, (int)sh - 1);
            int sy1 = (sy0 + 1 < sh) ? (sy0 + 1) : sy0;
            int wy1 = (fy_fp >> 8) & 0xFF;
            int wy0 = 256 - wy1;

            const uint16_t *r0 = src + (size_t)sy0 * sw;
            const uint16_t *r1 = src + (size_t)sy1 * sw;
            uint16_t *drow = dst + (size_t)y * dw;

            int prev_r = -1, prev_g = -1, prev_b = -1;
            for (uint16_t x = 0; x < dw; x++) {
                uint16_t dx = hflip ? (uint16_t)(dw - 1 - x) : x;
                int32_t fx_fp = base_x + (int32_t)dx * step_x;
                int sx0 = clamp_cam(fx_fp >> 16, 0, (int)sw - 1);
                int sx1 = (sx0 + 1 < sw) ? (sx0 + 1) : sx0;
                int wx1 = (fx_fp >> 8) & 0xFF;
                int wx0 = 256 - wx1;

                uint16_t p00 = r0[sx0], p01 = r0[sx1];
                uint16_t p10 = r1[sx0], p11 = r1[sx1];

                int tr0 = (((p00 >> 11) & 0x1F) * wx0 + ((p01 >> 11) & 0x1F) * wx1) >> 8;
                int tr1 = (((p10 >> 11) & 0x1F) * wx0 + ((p11 >> 11) & 0x1F) * wx1) >> 8;
                int cr  = (tr0 * wy0 + tr1 * wy1 + 128) >> 8;

                int tg0 = (((p00 >> 5) & 0x3F) * wx0 + ((p01 >> 5) & 0x3F) * wx1) >> 8;
                int tg1 = (((p10 >> 5) & 0x3F) * wx0 + ((p11 >> 5) & 0x3F) * wx1) >> 8;
                int cg  = (tg0 * wy0 + tg1 * wy1 + 128) >> 8;

                int tb0 = ((p00 & 0x1F) * wx0 + (p01 & 0x1F) * wx1) >> 8;
                int tb1 = ((p10 & 0x1F) * wx0 + (p11 & 0x1F) * wx1) >> 8;
                int cb  = (tb0 * wy0 + tb1 * wy1 + 128) >> 8;

                int or_ = cr, og = cg, ob = cb;
                if (prev_r >= 0) {
                    or_ = clamp_cam(cr + ((cr - prev_r) >> 2), 0, 31);
                    og  = clamp_cam(cg + ((cg - prev_g) >> 2), 0, 63);
                    ob  = clamp_cam(cb + ((cb - prev_b) >> 2), 0, 31);
                }
                prev_r = cr; prev_g = cg; prev_b = cb;
                drow[x] = (uint16_t)((or_ << 11) | (og << 5) | ob);
            }
            if (dw > 640 && (y & 63) == 63) vTaskDelay(1);
        }
        return;
    }

    /* Default (NONE): fast nearest-neighbor crop/scale in Q16 */
    for (uint16_t y = 0; y < dh; y++) {
        uint16_t dy = vflip ? (uint16_t)(dh - 1 - y) : y;
        int sy = clamp_cam((base_y + (int32_t)dy * step_y) >> 16, 0, (int)sh - 1);
        const uint16_t *srow = src + (size_t)sy * sw;
        uint16_t *drow = dst + (size_t)y * dw;
        for (uint16_t x = 0; x < dw; x++) {
            uint16_t dx = hflip ? (uint16_t)(dw - 1 - x) : x;
            int sx = clamp_cam((base_x + (int32_t)dx * step_x) >> 16, 0, (int)sw - 1);
            drow[x] = srow[sx];
        }
    }
}

static void render_synthetic_frame(uint16_t *dst, uint16_t w, uint16_t h, uint32_t tick)
{
    static const uint16_t bars[8] = {
        0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x18E3
    };
    for (uint16_t y = 0; y < h; y++) {
        uint16_t *row = dst + (size_t)y * w;
        for (uint16_t x = 0; x < w; x++) {
            int bi = ((x + (int)(tick * 2)) * 8 / w) & 7;
            row[x] = bars[bi];
        }
    }
}

static void cam_capture_task(void *arg)
{
    (void)arg;
    esp_err_t err = bsp_camera_start(NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "bsp_camera_start failed (%s), running synthetic test pattern", esp_err_to_name(err));
        snprintf(s_st.status, sizeof(s_st.status), "No sensor (test pattern)");
        uint32_t t = 0;
        while (1) {
            xSemaphoreTake(s_frame_lock, portMAX_DELAY);
            render_synthetic_frame(s_raw_frame, MAIX_CAM_W, MAIX_CAM_H, t++);
            s_raw_seq++;
            s_st.frame_count++;
            s_st.fps = 15.0f;
            xSemaphoreGive(s_frame_lock);
            vTaskDelay(pdMS_TO_TICKS(66));
        }
    }

    int fd = open(BSP_CAMERA_DEVICE, O_RDWR);
    if (fd < 0) {
        ESP_LOGE(TAG, "open(%s) failed: errno=%d", BSP_CAMERA_DEVICE, errno);
        snprintf(s_st.status, sizeof(s_st.status), "open %s err %d", BSP_CAMERA_DEVICE, errno);
        vTaskDelete(NULL);
        return;
    }

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd, VIDIOC_G_FMT, &fmt) != 0) {
        ESP_LOGE(TAG, "VIDIOC_G_FMT failed");
        close(fd);
        vTaskDelete(NULL);
        return;
    }

    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) != 0) {
        ESP_LOGW(TAG, "VIDIOC_S_FMT RGB565 failed, keeping default fmt 0x%lx", (unsigned long)fmt.fmt.pix.pixelformat);
        ioctl(fd, VIDIOC_G_FMT, &fmt);
    }

    uint16_t sw = (uint16_t)fmt.fmt.pix.width;
    uint16_t sh = (uint16_t)fmt.fmt.pix.height;
    s_st.sensor_w = sw;
    s_st.sensor_h = sh;
    ESP_LOGI(TAG, "MIPI-CSI ready: %ux%u fourcc=0x%lx", sw, sh, (unsigned long)fmt.fmt.pix.pixelformat);

    struct v4l2_requestbuffers req = {0};
    req.count = CAM_MMAP_BUFS;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd, VIDIOC_REQBUFS, &req) != 0) {
        ESP_LOGE(TAG, "VIDIOC_REQBUFS failed");
        close(fd);
        vTaskDelete(NULL);
        return;
    }

    uint8_t *bufs[CAM_MMAP_BUFS] = {0};
    size_t buflens[CAM_MMAP_BUFS] = {0};
    for (int i = 0; i < CAM_MMAP_BUFS; i++) {
        struct v4l2_buffer b = {0};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = (uint32_t)i;
        if (ioctl(fd, VIDIOC_QUERYBUF, &b) != 0) {
            ESP_LOGE(TAG, "VIDIOC_QUERYBUF %d failed", i);
            close(fd);
            vTaskDelete(NULL);
            return;
        }
        bufs[i] = (uint8_t *)mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        buflens[i] = b.length;
        if (bufs[i] == MAP_FAILED) {
            ESP_LOGE(TAG, "mmap %d failed", i);
            close(fd);
            vTaskDelete(NULL);
            return;
        }
        ioctl(fd, VIDIOC_QBUF, &b);
    }

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) {
        ESP_LOGE(TAG, "VIDIOC_STREAMON failed");
        close(fd);
        vTaskDelete(NULL);
        return;
    }

    s_st.initialized = true;
    s_st.streaming = true;
    snprintf(s_st.status, sizeof(s_st.status), "MIPI-CSI %ux%u", sw, sh);

    /* Attach thread-safe I2C device handle to OV2710 (0x36) for hardware exposure control */
    i2c_master_bus_handle_t i2c_bus = bsp_i2c_get_handle();
    if (i2c_bus) {
        const i2c_device_config_t ov_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = OV2710_I2C_ADDR,
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(i2c_bus, &ov_cfg, &s_ov_i2c) == ESP_OK) {
            ESP_LOGI(TAG, "OV2710 hardware exposure I2C handle ready (0x%02X)", OV2710_I2C_ADDR);
        }
    }

    int64_t fps_t0 = esp_timer_get_time();
    uint32_t fps_frames = 0;

    /* Auto-optimize both exposure & ISO at startup once OV2710 AEC/AGC warms up (~12 frames),
     * then lock both as manually set so manual exposure & ISO edits never affect each other. */
    ov_enable_auto_both();
    s_st.exp_evaluating = true;
    s_st.iso_evaluating = true;
    int exp_eval_settle = 12;
    int iso_eval_settle = 0;
    bool startup_eval_both = true;

    while (1) {
        /* Handle queued hardware exposure & ISO updates cleanly from the camera task */
        if (s_iso_auto_eval_req) {
            s_iso_auto_eval_req = false;
            s_iso_apply_req = false;
            startup_eval_both = false;
            if (exp_eval_settle > 0) {
                exp_eval_settle = 0;
                s_st.exp_evaluating = false;
            }
            ov_enable_auto_agc_only();
            iso_eval_settle = 8; /* Let sensor AGC converge over ~8 frames with exposure fixed */
        } else if (s_iso_apply_req) {
            s_iso_apply_req = false;
            if (startup_eval_both) {
                startup_eval_both = false;
                exp_eval_settle = 0;
                s_st.exp_evaluating = false;
            }
            iso_eval_settle = 0;
            s_st.iso_evaluating = false;
            ov_apply_iso(s_iso_target_manual, s_iso_idx);
        }
        if (s_exp_auto_eval_req) {
            s_exp_auto_eval_req = false;
            s_exp_apply_req = false;
            startup_eval_both = false;
            if (iso_eval_settle > 0) {
                iso_eval_settle = 0;
                s_st.iso_evaluating = false;
            }
            ov_enable_auto_aec_only();
            exp_eval_settle = 8; /* Let sensor AEC converge over ~8 frames with ISO fixed */
        } else if (s_exp_apply_req) {
            s_exp_apply_req = false;
            if (startup_eval_both) {
                startup_eval_both = false;
                s_st.iso_evaluating = false;
            }
            exp_eval_settle = 0;
            s_st.exp_evaluating = false;
            ov_apply_manual_exposure(s_exp_target_us);
        }

        struct v4l2_buffer b = {0};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (ioctl(fd, VIDIOC_DQBUF, &b) != 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (b.index < CAM_MMAP_BUFS && bufs[b.index]) {
            xSemaphoreTake(s_frame_lock, portMAX_DELAY);
            crop_scale_rgb565((const uint16_t *)bufs[b.index], sw, sh,
                              s_raw_frame, MAIX_CAM_W, MAIX_CAM_H,
                              s_st.zoom, s_st.sr_mode, s_st.hflip, s_st.vflip);
            s_raw_seq++;
            s_st.frame_count++;
            if (exp_eval_settle > 0) {
                exp_eval_settle--;
                if (exp_eval_settle == 0) {
                    bool do_both = startup_eval_both;
                    startup_eval_both = false;
                    evaluate_frame_exposure_optimum(s_raw_frame, MAIX_CAM_W, MAIX_CAM_H, do_both);
                }
            }
            if (iso_eval_settle > 0) {
                iso_eval_settle--;
                if (iso_eval_settle == 0) {
                    evaluate_frame_iso_optimum(s_raw_frame, MAIX_CAM_W, MAIX_CAM_H);
                }
            }
            xSemaphoreGive(s_frame_lock);

            /* Full native sensor resolution HW-JPEG path for hi-res photos & hi-res AVI filming */
            if ((s_photo_req || s_st.recording) && s_jpg_enc && s_jpg_lock) {
                uint16_t enc_w = (uint16_t)(sw & ~15u);
                uint16_t enc_h = (uint16_t)(sh & ~7u);
                if (enc_w >= 16 && enc_h >= 8 && xSemaphoreTake(s_jpg_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
                    bool want_photo = s_photo_req;
                    bool want_rec = s_st.recording && (s_rec_queue != NULL);
                    if ((want_photo || want_rec) && ensure_hires_jpeg_bufs(enc_w, enc_h)) {
                        size_t in_bytes = (size_t)enc_w * (size_t)enc_h * 2;
                        if (s_st.zoom <= 1.01f && !s_st.hflip && !s_st.vflip && enc_w == sw && enc_h == sh) {
                            memcpy(s_hires_in, bufs[b.index], in_bytes);
                        } else {
                            crop_scale_rgb565((const uint16_t *)bufs[b.index], sw, sh,
                                              (uint16_t *)s_hires_in, enc_w, enc_h,
                                              s_st.zoom, s_st.sr_mode, s_st.hflip, s_st.vflip);
                        }
                        /* Recalculate active CV filter pipeline freshly at full sensor resolution */
                        if (maix_filter_active_count() > 0) {
                            maix_filter_apply_active_pipeline((uint16_t *)s_hires_in, enc_w, enc_h);
                        }
                        jpeg_encode_cfg_t hcfg = {
                            .height = enc_h,
                            .width = enc_w,
                            .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
                            .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
                            .image_quality = want_photo ? 88 : 78,
                        };
                        uint32_t out_len = 0;
                        esp_err_t jerr = jpeg_encoder_process(s_jpg_enc, &hcfg, s_hires_in, in_bytes,
                                                              s_hires_out, (uint32_t)s_hires_out_cap, &out_len);
                        if (jerr == ESP_OK && out_len > 0) {
                            if (want_photo) {
                                esp_err_t perr = ESP_FAIL;
                                FILE *pf = fopen(s_photo_path_buf, "wb");
                                if (pf) {
                                    size_t wr = fwrite(s_hires_out, 1, out_len, pf);
                                    fflush(pf);
                                    fclose(pf);
                                    if (wr == out_len) {
                                        s_st.photo_count++;
                                        strncpy(s_st.last_file, s_photo_path_buf, sizeof(s_st.last_file) - 1);
                                        perr = ESP_OK;
                                        ESP_LOGI(TAG, "Saved hi-res photo %s (%ux%u, %lu bytes)",
                                                 s_photo_path_buf, (unsigned)enc_w, (unsigned)enc_h, (unsigned long)out_len);
                                    }
                                }
                                s_photo_err = perr;
                                s_photo_req = false;
                                if (s_photo_done_sem) xSemaphoreGive(s_photo_done_sem);
                            }
                            if (want_rec && s_st.recording && s_rec_queue) {
                                uint8_t *jb = (uint8_t *)heap_caps_malloc(out_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                                if (jb) {
                                    memcpy(jb, s_hires_out, out_len);
                                    rec_pkt_t pkt = {.data = jb, .len = out_len};
                                    if (xQueueSend(s_rec_queue, &pkt, 0) != pdTRUE) {
                                        free(jb);
                                    }
                                }
                            }
                        } else if (want_photo) {
                            ESP_LOGE(TAG, "Hi-res JPEG encode failed (%ux%u): %s",
                                     (unsigned)enc_w, (unsigned)enc_h, esp_err_to_name(jerr));
                            s_photo_err = ESP_FAIL;
                            s_photo_req = false;
                            if (s_photo_done_sem) xSemaphoreGive(s_photo_done_sem);
                        }
                    } else if (want_photo) {
                        ESP_LOGE(TAG, "No PSRAM for hi-res JPEG (%ux%u)", (unsigned)enc_w, (unsigned)enc_h);
                        s_photo_err = ESP_ERR_NO_MEM;
                        s_photo_req = false;
                        if (s_photo_done_sem) xSemaphoreGive(s_photo_done_sem);
                    }
                    if (!s_st.recording && !s_photo_req) {
                        free_hires_jpeg_bufs();
                    }
                    xSemaphoreGive(s_jpg_lock);
                }
            }
        }

        ioctl(fd, VIDIOC_QBUF, &b);

        fps_frames++;
        int64_t now = esp_timer_get_time();
        if (now - fps_t0 >= 1000000) {
            s_st.fps = (float)fps_frames * 1000000.0f / (float)(now - fps_t0);
            fps_frames = 0;
            fps_t0 = now;
            if (!s_st.iso_manual && s_i2c_lock && s_ov_i2c) {
                xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
                s_st.iso = ov_read_iso_locked();
                xSemaphoreGive(s_i2c_lock);
            }
        }
    }
}

esp_err_t maix_cam_init(void)
{
    if (s_frame_lock) return ESP_OK;
    s_frame_lock = xSemaphoreCreateMutex();
    s_jpg_lock = xSemaphoreCreateMutex();
    s_i2c_lock = xSemaphoreCreateMutex();
    s_rec_lock = xSemaphoreCreateMutex();
    s_photo_done_sem = xSemaphoreCreateBinary();
    s_raw_frame = (uint16_t *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, sizeof(uint16_t),
                                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_raw_frame) return ESP_ERR_NO_MEM;

    maix_cfg_t *cfg = maix_cfg_get();
    s_st.hflip = cfg->hflip;
    s_st.vflip = cfg->vflip;

    maix_filter_init();
    s_st.filter = maix_filter_first_active();
    s_st.xor_contrast = (s_st.filter == MAIX_FLT_XOR_CONTRAST);

    init_hw_jpeg();
    xTaskCreatePinnedToCore(cam_capture_task, "maix_cam", 6144, NULL, 6, NULL, 0);
    return ESP_OK;
}

void maix_cam_get_status(maix_cam_status_t *out)
{
    if (!out) return;
    *out = s_st;
    out->filter = maix_filter_first_active();
    out->xor_contrast = (out->filter == MAIX_FLT_XOR_CONTRAST);
}

/* Exact symmetric exponential zoom steps from 1.00x to 20.00x (ratio 20^(1/19) ~= 1.1708 per step) */
static const float k_zoom_steps[] = {
     1.00f,  1.17f,  1.37f,  1.61f,  1.88f,
     2.20f,  2.58f,  3.02f,  3.53f,  4.14f,
     4.84f,  5.67f,  6.64f,  7.77f,  9.10f,
    10.65f, 12.47f, 14.60f, 17.09f, 20.00f,
};
static const int k_zoom_step_count = (int)(sizeof(k_zoom_steps) / sizeof(k_zoom_steps[0]));
static int s_zoom_idx = 0;

void maix_cam_set_zoom(float zoom)
{
    if (zoom < 1.0f) zoom = 1.0f;
    if (zoom > 20.0f) zoom = 20.0f;
    s_st.zoom = zoom;
    /* Keep discrete step index synchronized with nearest exponential step */
    int best = 0;
    float best_d = fabsf(zoom - k_zoom_steps[0]);
    for (int i = 1; i < k_zoom_step_count; i++) {
        float d = fabsf(zoom - k_zoom_steps[i]);
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    s_zoom_idx = best;
}

void maix_cam_zoom_step(int delta)
{
    int nxt = s_zoom_idx + delta;
    if (nxt < 0) nxt = 0;
    if (nxt >= k_zoom_step_count) nxt = k_zoom_step_count - 1;
    s_zoom_idx = nxt;
    s_st.zoom = k_zoom_steps[s_zoom_idx];
}

float maix_cam_get_zoom(void) { return s_st.zoom; }

void maix_cam_exposure_step(int delta)
{
    if (delta == 0) return;
    /* Sync index from current hardware exposure on first manual step */
    if (!s_st.exp_manual && s_i2c_lock && s_ov_i2c) {
        xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
        uint32_t cur = ov_read_exposure_us_locked();
        xSemaphoreGive(s_i2c_lock);
        s_exp_idx = find_nearest_exp_idx(cur);
    }
    int nxt = s_exp_idx + (delta > 0 ? 1 : -1);
    if (nxt < 0) nxt = 0;
    if (nxt >= k_exp_step_count) nxt = k_exp_step_count - 1;
    s_exp_idx = nxt;
    s_exp_target_us = k_exp_steps_us[s_exp_idx];
    s_st.exposure_us = s_exp_target_us;
    s_st.exp_manual = true;
    s_st.exp_evaluating = false;
    s_exp_auto_eval_req = false;
    s_exp_apply_req = true;
}

void maix_cam_exposure_auto_eval(void)
{
    if (!s_st.initialized) {
        /* Fallback when running synthetic pattern without sensor */
        s_exp_idx = 12;
        s_st.exposure_us = k_exp_steps_us[s_exp_idx];
        s_st.exp_manual = true;
        s_st.exp_evaluating = false;
        return;
    }
    s_st.exp_evaluating = true;
    s_exp_auto_eval_req = true;
}

uint32_t maix_cam_get_exposure_us(void) { return s_st.exposure_us; }
bool maix_cam_is_exposure_evaluating(void) { return s_st.exp_evaluating; }

void maix_cam_format_exposure(uint32_t us, char *out, size_t out_cap)
{
    if (!out || out_cap == 0) return;
    if (us == 0) {
        snprintf(out, out_cap, "AUTO");
    } else if (us < 500000) {
        uint32_t denom = (uint32_t)((1000000.0f / (float)us) + 0.5f);
        if (denom >= 2) {
            snprintf(out, out_cap, "1/%lus", (unsigned long)denom);
        } else {
            snprintf(out, out_cap, "%.2fs", (float)us / 1000000.0f);
        }
    } else {
        snprintf(out, out_cap, "%.1fs", (float)us / 1000000.0f);
    }
}

void maix_cam_iso_step(int delta)
{
    if (delta == 0) return;
    /* Sync index from current hardware ISO on first manual step */
    if (!s_st.iso_manual && s_i2c_lock && s_ov_i2c) {
        xSemaphoreTake(s_i2c_lock, portMAX_DELAY);
        uint16_t cur = ov_read_iso_locked();
        xSemaphoreGive(s_i2c_lock);
        s_iso_idx = find_nearest_iso_idx(cur);
    }
    if (s_iso_idx < 1) s_iso_idx = 1;
    int nxt = s_iso_idx + (delta > 0 ? 1 : -1);
    if (nxt < 1) nxt = 1;
    if (nxt >= k_iso_step_count) nxt = k_iso_step_count - 1;
    s_iso_idx = nxt;
    s_iso_target_manual = true;
    s_iso_target_val = k_iso_steps[s_iso_idx];
    s_st.iso_manual = true;
    s_st.iso = s_iso_target_val;
    s_st.iso_evaluating = false;
    s_iso_auto_eval_req = false;
    s_iso_apply_req = true;
}

void maix_cam_set_iso(uint16_t iso)
{
    if (iso == 0) {
        maix_cam_iso_auto_eval();
        return;
    }
    int best = find_nearest_iso_idx(iso);
    s_iso_idx = best;
    s_iso_target_manual = true;
    s_iso_target_val = k_iso_steps[best];
    s_st.iso_manual = true;
    s_st.iso = s_iso_target_val;
    s_st.iso_evaluating = false;
    s_iso_auto_eval_req = false;
    s_iso_apply_req = true;
}

void maix_cam_iso_auto_eval(void)
{
    if (!s_st.initialized) {
        /* Fallback when running synthetic pattern without sensor */
        s_iso_idx = 1;
        s_st.iso = k_iso_steps[s_iso_idx];
        s_st.iso_manual = true;
        s_st.iso_evaluating = false;
        return;
    }
    s_st.iso_evaluating = true;
    s_iso_auto_eval_req = true;
}

uint16_t maix_cam_get_iso(void) { return s_st.iso ? s_st.iso : 100; }
bool maix_cam_is_iso_manual(void) { return s_st.iso_manual; }
bool maix_cam_is_iso_evaluating(void) { return s_st.iso_evaluating; }

void maix_cam_format_iso(uint16_t iso, bool manual, char *out, size_t out_cap)
{
    if (!out || out_cap == 0) return;
    if (!manual) {
        snprintf(out, out_cap, "AUTO");
    } else {
        snprintf(out, out_cap, "%u", (unsigned)(iso ? iso : 100));
    }
}

void maix_cam_set_sr_mode(maix_cam_sr_mode_t mode)
{
    if (mode >= MAIX_CAM_SR_COUNT) mode = MAIX_CAM_SR_NONE;
    s_st.sr_mode = mode;
}

maix_cam_sr_mode_t maix_cam_get_sr_mode(void) { return s_st.sr_mode; }

const char *maix_cam_sr_mode_name(maix_cam_sr_mode_t mode)
{
    switch (mode) {
    case MAIX_CAM_SR_FAST: return "FAST";
    case MAIX_CAM_SR_HQ:   return "HQ";
    default:               return "OFF";
    }
}

void maix_cam_set_xor_contrast(bool enable)
{
    maix_filter_pipeline_t pipe;
    maix_filter_get_active_pipeline(&pipe);
    pipe.cfg[MAIX_FLT_XOR_CONTRAST].enabled = enable;
    maix_filter_set_active_pipeline(&pipe, true);
    s_st.filter = maix_filter_first_active();
    s_st.xor_contrast = enable;
}

bool maix_cam_get_xor_contrast(void)
{
    maix_filter_pipeline_t pipe;
    maix_filter_get_active_pipeline(&pipe);
    return pipe.cfg[MAIX_FLT_XOR_CONTRAST].enabled;
}

void maix_cam_set_filter(maix_filter_id_t flt)
{
    if ((unsigned)flt >= MAIX_FLT_COUNT) flt = MAIX_FLT_NONE;
    if (flt == MAIX_FLT_NONE) {
        maix_filter_reset_all(true);
    } else {
        maix_filter_pipeline_t pipe;
        maix_filter_get_active_pipeline(&pipe);
        for (int i = 1; i < MAIX_FLT_COUNT; i++) pipe.cfg[i].enabled = false;
        pipe.cfg[flt].enabled = true;
        maix_filter_set_active_pipeline(&pipe, true);
    }
    s_st.filter = flt;
    s_st.xor_contrast = (flt == MAIX_FLT_XOR_CONTRAST);
}

maix_filter_id_t maix_cam_get_filter(void)
{
    s_st.filter = maix_filter_first_active();
    return s_st.filter;
}

maix_filter_id_t maix_cam_filter_step(int delta)
{
    int cur = (int)maix_filter_first_active();
    int nxt = (cur + delta) % (int)MAIX_FLT_COUNT;
    if (nxt < 0) nxt += (int)MAIX_FLT_COUNT;
    maix_cam_set_filter((maix_filter_id_t)nxt);
    return s_st.filter;
}

void maix_cam_set_flip(bool hflip, bool vflip)
{
    s_st.hflip = hflip;
    s_st.vflip = vflip;
}

bool maix_cam_read_rgb565(uint16_t *dst, uint16_t w, uint16_t h, uint32_t timeout_ms)
{
    if (!dst || !s_raw_frame || !s_frame_lock) return false;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (s_raw_seq == 0 && esp_timer_get_time() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    xSemaphoreTake(s_frame_lock, portMAX_DELAY);
    if (w == MAIX_CAM_W && h == MAIX_CAM_H) {
        memcpy(dst, s_raw_frame, (size_t)w * h * 2);
    } else {
        crop_scale_rgb565(s_raw_frame, MAIX_CAM_W, MAIX_CAM_H, dst, w, h, 1.0f, MAIX_CAM_SR_NONE, false, false);
    }
    xSemaphoreGive(s_frame_lock);
    return s_raw_seq > 0;
}

void maix_cam_publish_display_frame(const uint16_t *rgb565, uint16_t w, uint16_t h)
{
    if (!rgb565 || !s_jpg_enc || !s_jpg_in || !s_jpg_out || !s_latest_jpg) return;

    /* Rate-limit HW JPEG encoding (~20 fps idle, ~10 fps while filming hi-res) */
    int64_t now = esp_timer_get_time();
    int64_t min_gap = s_st.recording ? 100000 : 48000;
    if ((now - s_last_jpg_us) < min_gap) return;

    size_t bytes = (size_t)w * h * 2;
    if (bytes > s_jpg_in_cap) return;

    if (xSemaphoreTake(s_jpg_lock, pdMS_TO_TICKS(20)) != pdTRUE) return;
    memcpy(s_jpg_in, rgb565, bytes);

    jpeg_encode_cfg_t enc_cfg = {
        .height = h,
        .width = w,
        .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
        .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
        .image_quality = 75,
    };
    uint32_t out_len = 0;
    if (jpeg_encoder_process(s_jpg_enc, &enc_cfg, s_jpg_in, bytes,
                             s_jpg_out, (uint32_t)s_jpg_out_cap, &out_len) == ESP_OK && out_len > 0) {
        if (out_len <= CAM_JPEG_MAX_BYTES) {
            memcpy(s_latest_jpg, s_jpg_out, out_len);
            s_latest_jpg_len = out_len;
            s_last_jpg_us = now;
        }
    }
    xSemaphoreGive(s_jpg_lock);
}

bool maix_cam_get_latest_jpeg(uint8_t *dst, size_t dst_cap, size_t *out_len)
{
    if (!dst || !out_len || !s_jpg_lock || !s_latest_jpg) return false;
    bool ok = false;
    if (xSemaphoreTake(s_jpg_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (s_latest_jpg_len > 0 && s_latest_jpg_len <= dst_cap) {
            memcpy(dst, s_latest_jpg, s_latest_jpg_len);
            *out_len = s_latest_jpg_len;
            ok = true;
        }
        xSemaphoreGive(s_jpg_lock);
    }
    return ok;
}

bool maix_cam_encode_jpeg_buf(const uint16_t *rgb565, uint16_t w, uint16_t h,
                              uint8_t quality, uint8_t *dst, size_t dst_cap, size_t *out_len)
{
    if (!rgb565 || !dst || !out_len || !s_jpg_enc || !s_jpg_lock || !s_jpg_in || !s_jpg_out) return false;
    size_t bytes = (size_t)w * h * 2;
    if (bytes > s_jpg_in_cap) return false;

    bool ok = false;
    if (xSemaphoreTake(s_jpg_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        memcpy(s_jpg_in, rgb565, bytes);
        jpeg_encode_cfg_t enc_cfg = {
            .height = h,
            .width = w,
            .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
            .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
            .image_quality = quality > 0 && quality <= 95 ? quality : 80,
        };
        uint32_t encoded_len = 0;
        if (jpeg_encoder_process(s_jpg_enc, &enc_cfg, s_jpg_in, bytes,
                                 s_jpg_out, (uint32_t)s_jpg_out_cap, &encoded_len) == ESP_OK &&
            encoded_len > 0 && encoded_len <= dst_cap) {
            memcpy(dst, s_jpg_out, encoded_len);
            *out_len = encoded_len;
            ok = true;
        }
        xSemaphoreGive(s_jpg_lock);
    }
    return ok;
}

esp_err_t maix_cam_capture_photo(char *out_path, size_t out_path_len)
{
    if (!s_jpg_lock || !s_latest_jpg) return ESP_ERR_INVALID_STATE;
    char path[96];
    next_media_path(false, path, sizeof(path));

    /* Primary path: capture full native sensor resolution frame directly in cam_capture_task */
    if (s_st.streaming && s_st.sensor_w >= 16 && s_st.sensor_h >= 8 && s_photo_done_sem) {
        xSemaphoreTake(s_photo_done_sem, 0); /* Clear stale signal */
        strncpy(s_photo_path_buf, path, sizeof(s_photo_path_buf) - 1);
        s_photo_path_buf[sizeof(s_photo_path_buf) - 1] = '\0';
        s_photo_err = ESP_ERR_TIMEOUT;
        s_photo_req = true;
        if (xSemaphoreTake(s_photo_done_sem, pdMS_TO_TICKS(15000)) == pdTRUE && s_photo_err == ESP_OK) {
            if (out_path && out_path_len > 0) {
                strncpy(out_path, s_photo_path_buf, out_path_len - 1);
                out_path[out_path_len - 1] = '\0';
            }
            return ESP_OK;
        }
        s_photo_req = false;
    }

    /* Fallback (synthetic test pattern / no sensor): save latest 320x240 JPEG */
    esp_err_t err = ESP_FAIL;
    if (xSemaphoreTake(s_jpg_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        if (s_latest_jpg_len > 0) {
            FILE *f = fopen(path, "wb");
            if (f) {
                size_t wr = fwrite(s_latest_jpg, 1, s_latest_jpg_len, f);
                fclose(f);
                if (wr == s_latest_jpg_len) {
                    s_st.photo_count++;
                    strncpy(s_st.last_file, path, sizeof(s_st.last_file) - 1);
                    if (out_path && out_path_len > 0) {
                        strncpy(out_path, path, out_path_len - 1);
                        out_path[out_path_len - 1] = '\0';
                    }
                    err = ESP_OK;
                    ESP_LOGI(TAG, "Saved fallback photo %s (%u bytes)", path, (unsigned)s_latest_jpg_len);
                }
            }
        }
        xSemaphoreGive(s_jpg_lock);
    }
    return err;
}

esp_err_t maix_cam_record_toggle(char *out_path, size_t out_path_len)
{
    if (!s_rec_lock || !s_jpg_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_rec_lock, portMAX_DELAY);

    /* Do not start/stop while a previous movie is still finalizing */
    if (s_st.saving_movie) {
        xSemaphoreGive(s_rec_lock);
        return ESP_ERR_INVALID_STATE;
    }

    if (s_st.recording) {
        s_st.recording = false;
        s_st.saving_movie = true;
        s_st.save_progress = 5;
        snprintf(s_st.save_stage, sizeof(s_st.save_stage), "Flushing frames...");
        if (s_rec_queue) {
            rec_pkt_t sentinel = {.data = NULL, .len = 0};
            xQueueSend(s_rec_queue, &sentinel, pdMS_TO_TICKS(500));
        }
        if (out_path && out_path_len > 0) {
            strncpy(out_path, s_rec_path, out_path_len - 1);
            out_path[out_path_len - 1] = '\0';
        }
        ESP_LOGI(TAG, "Stopping hi-res video recording (%lu frames), finalizing %s...",
                 (unsigned long)s_st.rec_frames, s_rec_path);
        xSemaphoreGive(s_rec_lock);
        return ESP_OK;
    }

    uint16_t enc_w = (s_st.sensor_w >= 16) ? (uint16_t)(s_st.sensor_w & ~15u) : MAIX_CAM_W;
    uint16_t enc_h = (s_st.sensor_h >= 8)  ? (uint16_t)(s_st.sensor_h & ~7u)  : MAIX_CAM_H;
    next_media_path(true, s_rec_path, sizeof(s_rec_path));

    s_rec_file = fopen(s_rec_path, "wb");
    if (!s_rec_file) {
        ESP_LOGE(TAG, "Cannot open movie file: %s", s_rec_path);
        xSemaphoreGive(s_rec_lock);
        return ESP_FAIL;
    }

    /* Reserve 224-byte RIFF/AVI header to be patched upon save */
    uint8_t init_hdr[CAM_AVI_HDR_SIZE];
    build_avi_header(init_hdr, enc_w, enc_h, 0, 66667, 262144, 0);
    if (fwrite(init_hdr, 1, CAM_AVI_HDR_SIZE, s_rec_file) != CAM_AVI_HDR_SIZE) {
        fclose(s_rec_file);
        s_rec_file = NULL;
        remove(s_rec_path);
        xSemaphoreGive(s_rec_lock);
        return ESP_FAIL;
    }

    s_rec_queue = xQueueCreate(CAM_REC_QUEUE_LEN, sizeof(rec_pkt_t));
    if (!s_rec_queue) {
        fclose(s_rec_file);
        s_rec_file = NULL;
        remove(s_rec_path);
        xSemaphoreGive(s_rec_lock);
        return ESP_ERR_NO_MEM;
    }

    s_rec_enc_w = enc_w;
    s_rec_enc_h = enc_h;
    s_rec_start_us = esp_timer_get_time();
    s_st.rec_w = enc_w;
    s_st.rec_h = enc_h;
    s_st.rec_frames = 0;
    s_st.save_progress = 0;
    s_st.save_stage[0] = '\0';
    s_st.recording = true;
    strncpy(s_st.last_file, s_rec_path, sizeof(s_st.last_file) - 1);

    if (xTaskCreatePinnedToCore(rec_writer_task, "maix_rec", 6144, NULL, 4, &s_rec_task, 1) != pdPASS) {
        s_st.recording = false;
        vQueueDelete(s_rec_queue);
        s_rec_queue = NULL;
        fclose(s_rec_file);
        s_rec_file = NULL;
        remove(s_rec_path);
        xSemaphoreGive(s_rec_lock);
        return ESP_ERR_NO_MEM;
    }

    if (out_path && out_path_len > 0) {
        strncpy(out_path, s_rec_path, out_path_len - 1);
        out_path[out_path_len - 1] = '\0';
    }
    ESP_LOGI(TAG, "Started hi-res video recording: %s (%ux%u)",
             s_rec_path, (unsigned)enc_w, (unsigned)enc_h);
    xSemaphoreGive(s_rec_lock);
    return ESP_OK;
}

bool maix_cam_is_recording(void) { return s_st.recording; }
bool maix_cam_is_saving_movie(void) { return s_st.saving_movie; }

uint8_t maix_cam_get_save_progress(char *stage_out, size_t stage_cap)
{
    if (stage_out && stage_cap > 0) {
        strncpy(stage_out, s_st.save_stage, stage_cap - 1);
        stage_out[stage_cap - 1] = '\0';
    }
    return s_st.save_progress;
}

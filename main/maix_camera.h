#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "maix_filters.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_CAM_W  320
#define MAIX_CAM_H  240

typedef enum {
    MAIX_CAM_SR_NONE = 0, /* Default: standard nearest-neighbor crop/scale */
    MAIX_CAM_SR_FAST = 1, /* Step 1: fast bilinear + inline detail boost (near-zero cost) */
    MAIX_CAM_SR_HQ   = 2, /* Step 2: Catmull-Rom bicubic + edge-directed residual AI SR */
    MAIX_CAM_SR_COUNT
} maix_cam_sr_mode_t;

typedef struct {
    bool initialized;
    bool streaming;
    bool recording;
    bool saving_movie;          /* true while finalizing/saving recorded movie */
    uint8_t save_progress;      /* 0..100% progress while saving recorded movie */
    uint16_t sensor_w;
    uint16_t sensor_h;
    uint16_t rec_w;             /* Active/last movie width (native sensor res) */
    uint16_t rec_h;             /* Active/last movie height (native sensor res) */
    float fps;
    float zoom;                 /* 1.0 .. 20.0 */
    uint32_t exposure_us;       /* Current exposure time in microseconds */
    bool exp_manual;            /* true = manual shutter, false = auto-evaluated/AE */
    bool exp_evaluating;        /* true while auto optimum evaluation is running */
    uint16_t iso;               /* Current ISO equivalent (100..3200; 0 = unknown) */
    bool iso_manual;            /* true = manual OV2710 AGC gain, false = AUTO AGC */
    bool iso_evaluating;        /* true while auto ISO optimum evaluation is running */
    maix_cam_sr_mode_t sr_mode; /* 0=OFF, 1=FAST, 2=HQ */
    bool xor_contrast;          /* Neighbor-pixel XOR contrast enhancement (compat alias) */
    maix_filter_id_t filter;    /* Active live MaixCAM2 / K230 filter preset */
    bool hflip;
    bool vflip;
    uint32_t frame_count;
    uint32_t photo_count;
    uint32_t rec_frames;
    char status[64];
    char save_stage[32];
    char last_file[96];
} maix_cam_status_t;

esp_err_t maix_cam_init(void);
void maix_cam_get_status(maix_cam_status_t *out);

void maix_cam_set_zoom(float zoom);
void maix_cam_zoom_step(int delta);
float maix_cam_get_zoom(void);

/* Shutter speed / exposure time (Belichtungszeit) control on OV2710 */
void maix_cam_exposure_step(int delta); /* +1 = longer exposure, -1 = shorter exposure */
void maix_cam_exposure_auto_eval(void); /* Evaluate scene & lock optimal exposure time */
uint32_t maix_cam_get_exposure_us(void);
bool maix_cam_is_exposure_evaluating(void);
void maix_cam_format_exposure(uint32_t us, char *out, size_t out_cap);

/* Hardware analog gain / ISO control on OV2710 (100, 200, 400, 800, 1600, 3200) */
void maix_cam_iso_step(int delta);       /* +1 = higher ISO, -1 = lower ISO (manual, keeps exposure fixed) */
void maix_cam_set_iso(uint16_t iso);     /* 0 = auto-optimize & lock manual, or 100..3200 manual */
void maix_cam_iso_auto_eval(void);       /* Evaluate scene & lock optimal ISO as manual (keeps exposure fixed) */
uint16_t maix_cam_get_iso(void);
bool maix_cam_is_iso_manual(void);
bool maix_cam_is_iso_evaluating(void);
void maix_cam_format_iso(uint16_t iso, bool manual, char *out, size_t out_cap);
void maix_cam_set_sr_mode(maix_cam_sr_mode_t mode);
maix_cam_sr_mode_t maix_cam_get_sr_mode(void);
const char *maix_cam_sr_mode_name(maix_cam_sr_mode_t mode);
void maix_cam_set_xor_contrast(bool enable);
bool maix_cam_get_xor_contrast(void);
void maix_cam_set_filter(maix_filter_id_t flt);
maix_filter_id_t maix_cam_get_filter(void);
maix_filter_id_t maix_cam_filter_step(int delta);
void maix_cam_set_flip(bool hflip, bool vflip);

/* Capture latest 320x240 RGB565 frame into dst (must be >= 320*240*2 bytes).
 * Returns true if a real camera frame was copied (or synthetic test card if no sensor). */
bool maix_cam_read_rgb565(uint16_t *dst, uint16_t w, uint16_t h, uint32_t timeout_ms);

/* Publish a processed/annotated 320x240 RGB565 frame to the HW JPEG streamer
 * so the Web IDE & MJPEG stream show exact AI/CV/MaixPy overlays! */
void maix_cam_publish_display_frame(const uint16_t *rgb565, uint16_t w, uint16_t h);

/* Copy the latest HW-encoded JPEG frame (from published display or raw camera) */
bool maix_cam_get_latest_jpeg(uint8_t *dst, size_t dst_cap, size_t *out_len);

/* Hardware-encode an arbitrary RGB565 buffer (e.g. 320x240 triangle texture atlas) to JPEG */
bool maix_cam_encode_jpeg_buf(const uint16_t *rgb565, uint16_t w, uint16_t h,
                              uint8_t quality, uint8_t *dst, size_t dst_cap, size_t *out_len);

/* Save current frame as highest-resolution JPEG photo to SD/SPIFFS */
esp_err_t maix_cam_capture_photo(char *out_path, size_t out_path_len);

/* Start / stop highest-resolution AVI (MJPEG) video recording to SD card (with async save progress) */
esp_err_t maix_cam_record_toggle(char *out_path, size_t out_path_len);
bool maix_cam_is_recording(void);
bool maix_cam_is_saving_movie(void);
uint8_t maix_cam_get_save_progress(char *stage_out, size_t stage_cap);

#ifdef __cplusplus
}
#endif

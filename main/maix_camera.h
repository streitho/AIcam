#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_CAM_W  320
#define MAIX_CAM_H  240

typedef struct {
    bool initialized;
    bool streaming;
    bool recording;
    uint16_t sensor_w;
    uint16_t sensor_h;
    float fps;
    float zoom;         /* 1.0 .. 4.0 */
    bool hflip;
    bool vflip;
    uint32_t frame_count;
    uint32_t photo_count;
    uint32_t rec_frames;
    char status[64];
    char last_file[96];
} maix_cam_status_t;

esp_err_t maix_cam_init(void);
void maix_cam_get_status(maix_cam_status_t *out);

void maix_cam_set_zoom(float zoom);
float maix_cam_get_zoom(void);
void maix_cam_set_flip(bool hflip, bool vflip);

/* Capture latest 320x240 RGB565 frame into dst (must be >= 320*240*2 bytes).
 * Returns true if a real camera frame was copied (or synthetic test card if no sensor). */
bool maix_cam_read_rgb565(uint16_t *dst, uint16_t w, uint16_t h, uint32_t timeout_ms);

/* Publish a processed/annotated 320x240 RGB565 frame to the HW JPEG streamer
 * so the Web IDE & MJPEG stream show exact AI/CV/MaixPy overlays! */
void maix_cam_publish_display_frame(const uint16_t *rgb565, uint16_t w, uint16_t h);

/* Copy the latest HW-encoded JPEG frame (from published display or raw camera) */
bool maix_cam_get_latest_jpeg(uint8_t *dst, size_t dst_cap, size_t *out_len);

/* Save current frame as JPEG photo to SD/SPIFFS */
esp_err_t maix_cam_capture_photo(char *out_path, size_t out_path_len);

/* Start / stop MJPEG video recording to SD card */
esp_err_t maix_cam_record_toggle(char *out_path, size_t out_path_len);
bool maix_cam_is_recording(void);

#ifdef __cplusplus
}
#endif

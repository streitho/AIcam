#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Standard RGB565 colors (little-endian) */
#define MAIX_RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | (((b) & 0xF8) >> 3)))
#define MAIX_COL_RED     MAIX_RGB565(255, 48, 48)
#define MAIX_COL_GREEN   MAIX_RGB565(40, 235, 90)
#define MAIX_COL_BLUE    MAIX_RGB565(50, 145, 255)
#define MAIX_COL_YELLOW  MAIX_RGB565(255, 225, 40)
#define MAIX_COL_CYAN    MAIX_RGB565(40, 235, 245)
#define MAIX_COL_MAGENTA MAIX_RGB565(245, 65, 220)
#define MAIX_COL_WHITE   MAIX_RGB565(255, 255, 255)
#define MAIX_COL_BLACK   MAIX_RGB565(0, 0, 0)
#define MAIX_COL_ORANGE  MAIX_RGB565(255, 145, 30)

typedef struct {
    int8_t l_min, l_max;
    int8_t a_min, a_max;
    int8_t b_min, b_max;
} maix_lab_thresh_t;

typedef struct {
    int x, y, w, h;
    int cx, cy;
    int pixels;
    int code;
} maix_blob_t;

typedef struct {
    int x1, y1, x2, y2;
    int theta;
    int rho;
    int magnitude;
} maix_line_t;

typedef struct {
    int x, y, w, h;
    int corners[8]; /* 3 finder centers + inferred 4th corner */
    char payload[64];
} maix_qrcode_t;

typedef struct {
    bool detected;
    int x, y, w, h;
    int changed_pixels;
    float energy;
} maix_motion_t;

typedef struct {
    int r_mean, g_mean, b_mean;
    int l_mean, a_mean, lab_b_mean;
    int l_min, l_max;
} maix_stats_t;

/* Drawing primitives on RGB565 buffer */
void maix_draw_pixel(uint16_t *fb, int w, int h, int x, int y, uint16_t color);
void maix_draw_rect(uint16_t *fb, int w, int h, int x, int y, int rw, int rh, uint16_t color, int thickness);
void maix_draw_filled_rect(uint16_t *fb, int w, int h, int x, int y, int rw, int rh, uint16_t color);
void maix_draw_line(uint16_t *fb, int w, int h, int x0, int y0, int x1, int y1, uint16_t color, int thickness);
void maix_draw_circle(uint16_t *fb, int w, int h, int cx, int cy, int r, uint16_t color, int thickness);
void maix_draw_cross(uint16_t *fb, int w, int h, int cx, int cy, uint16_t color, int size);
void maix_draw_string(uint16_t *fb, int w, int h, int x, int y, const char *str, uint16_t color, int scale);

/* Built-in LAB color presets: 0=Red, 1=Green, 2=Blue, 3=Yellow */
const char *maix_cv_preset_name(int idx);
maix_lab_thresh_t maix_cv_preset_thresh(int idx);
uint16_t maix_cv_preset_color(int idx);

/* Classical CV algorithms */
int maix_cv_find_blobs(const uint16_t *fb, int w, int h,
                       const maix_lab_thresh_t *thresholds, int num_thresh,
                       int area_threshold, int pixels_threshold,
                       maix_blob_t *out_blobs, int max_blobs);

int maix_cv_find_lines(const uint16_t *fb, int w, int h, int threshold,
                       maix_line_t *out_lines, int max_lines);

void maix_cv_find_edges(uint16_t *fb, int w, int h, int threshold, bool overlay);

int maix_cv_find_qrcodes(const uint16_t *fb, int w, int h,
                         maix_qrcode_t *out_qrs, int max_qrs);

void maix_cv_detect_motion(const uint16_t *fb, int w, int h, int diff_thresh, maix_motion_t *out);

void maix_cv_get_statistics(const uint16_t *fb, int w, int h, maix_stats_t *out);

/* Fast center-crop 320x240 -> 240x240 for ST7789 square LCD */
void maix_cv_crop_to_240(const uint16_t *src320x240, uint16_t *dst240x240);

/* Neighbor-pixel XOR contrast enhancement (in-place on RGB565 frame) */
void maix_cv_apply_xor_contrast(uint16_t *fb, int w, int h);

#ifdef __cplusplus
}
#endif

#include "maix_boot.h"
#include "maix_hw.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/esp32_p4_eye.h"
#include "driver/gpio.h"
#include "driver/jpeg_decode.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "maix_boot";

/* Embedded default cybernetic P4-EYE boot movie (main/boot_movie.mjpeg) */
extern const uint8_t _binary_boot_movie_mjpeg_start[];
extern const uint8_t _binary_boot_movie_mjpeg_end[];

#define BOOT_MAX_FILE_BYTES  (4 * 1024 * 1024)
#define BOOT_DEC_IN_CAP      (64 * 1024)
#define BOOT_DEC_OUT_MAX_W   320
#define BOOT_DEC_OUT_MAX_H   256
#define BOOT_TARGET_FRAME_US 41667LL /* 24 fps */

static uint8_t *load_file_to_psram(const char *path, size_t *out_len)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 128 || sz > BOOT_MAX_FILE_BYTES) {
        fclose(f);
        return NULL;
    }
    uint8_t *buf = (uint8_t *)heap_caps_malloc((size_t)sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    size_t rd = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    if (rd != (size_t)sz) {
        free(buf);
        return NULL;
    }
    *out_len = rd;
    return buf;
}

static bool find_next_jpeg(const uint8_t *data, size_t total, size_t *pos,
                           const uint8_t **frame_ptr, size_t *frame_len)
{
    size_t p = *pos;
    /* Find SOI (0xFF 0xD8) */
    while (p + 1 < total) {
        if (data[p] == 0xFF && data[p + 1] == 0xD8) break;
        p++;
    }
    if (p + 3 >= total) return false;

    size_t start = p;
    p += 2;
    /* Find EOI (0xFF 0xD9) */
    while (p + 1 < total) {
        if (data[p] == 0xFF && data[p + 1] == 0xD9) {
            *frame_ptr = data + start;
            *frame_len = (p + 2) - start;
            *pos = p + 2;
            return true;
        }
        p++;
    }
    return false;
}

static void copy_or_fit_240(const uint16_t *src, uint32_t sw, uint32_t sh, uint32_t stride_px, uint16_t *dst240)
{
    if (sw == 240 && sh == 240 && stride_px == 240) {
        memcpy(dst240, src, 240 * 240 * sizeof(uint16_t));
        return;
    }
    /* Center-square crop & nearest scale for arbitrary custom /sdcard/boot.mjpeg sizes */
    uint32_t side = sw < sh ? sw : sh;
    uint32_t x0 = (sw - side) / 2;
    uint32_t y0 = (sh - side) / 2;
    for (uint32_t y = 0; y < 240; y++) {
        uint32_t sy = y0 + (y * side) / 240;
        const uint16_t *srow = src + (size_t)sy * stride_px;
        uint16_t *drow = dst240 + (size_t)y * 240;
        for (uint32_t x = 0; x < 240; x++) {
            uint32_t sx = x0 + (x * side) / 240;
            drow[x] = srow[sx];
        }
    }
}

void maix_boot_play(lv_display_t *disp)
{
    if (!disp) return;

    const uint8_t *mjpeg = NULL;
    size_t mjpeg_len = 0;
    uint8_t *heap_mjpeg = NULL;
    const char *src_name = "embedded";

    /* 1. Custom movie override on microSD */
    if (maix_hw_sd_mounted()) {
        heap_mjpeg = load_file_to_psram(MAIX_SD_ROOT "/boot.mjpeg", &mjpeg_len);
        if (heap_mjpeg) {
            mjpeg = heap_mjpeg;
            src_name = MAIX_SD_ROOT "/boot.mjpeg";
        }
    }
    /* 2. Custom movie override on SPIFFS */
    if (!mjpeg && maix_hw_spiffs_mounted()) {
        heap_mjpeg = load_file_to_psram(MAIX_SPIFFS_ROOT "/boot.mjpeg", &mjpeg_len);
        if (heap_mjpeg) {
            mjpeg = heap_mjpeg;
            src_name = MAIX_SPIFFS_ROOT "/boot.mjpeg";
        }
    }
    /* 3. Built-in cybernetic P4-EYE movie in flash */
    if (!mjpeg) {
        mjpeg = _binary_boot_movie_mjpeg_start;
        mjpeg_len = (size_t)(_binary_boot_movie_mjpeg_end - _binary_boot_movie_mjpeg_start);
    }
    if (!mjpeg || mjpeg_len < 128) {
        ESP_LOGW(TAG, "No boot movie data available");
        free(heap_mjpeg);
        return;
    }

    jpeg_decoder_handle_t dec = NULL;
    jpeg_decode_engine_cfg_t eng_cfg = {
        .intr_priority = 0,
        .timeout_ms = 120,
    };
    if (jpeg_new_decoder_engine(&eng_cfg, &dec) != ESP_OK) {
        ESP_LOGE(TAG, "jpeg_new_decoder_engine failed");
        free(heap_mjpeg);
        return;
    }

    size_t in_cap = 0, out_cap = 0;
    jpeg_decode_memory_alloc_cfg_t in_cfg = {.buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER};
    jpeg_decode_memory_alloc_cfg_t out_cfg = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    uint8_t *in_buf = (uint8_t *)jpeg_alloc_decoder_mem(BOOT_DEC_IN_CAP, &in_cfg, &in_cap);
    uint8_t *out_buf = (uint8_t *)jpeg_alloc_decoder_mem(BOOT_DEC_OUT_MAX_W * BOOT_DEC_OUT_MAX_H * 2, &out_cfg, &out_cap);
    uint16_t *lcd_buf = (uint16_t *)heap_caps_calloc(240 * 240, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!in_buf || !out_buf || !lcd_buf) {
        ESP_LOGE(TAG, "Boot movie buffer alloc failed");
        free(in_buf);
        free(out_buf);
        free(lcd_buf);
        jpeg_del_decoder_engine(dec);
        free(heap_mjpeg);
        return;
    }

    lv_image_dsc_t img_dsc;
    memset(&img_dsc, 0, sizeof(img_dsc));
    img_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    img_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    img_dsc.header.w = 240;
    img_dsc.header.h = 240;
    img_dsc.header.stride = 240 * 2;
    img_dsc.data_size = 240 * 240 * 2;
    img_dsc.data = (const uint8_t *)lcd_buf;

    lv_obj_t *scr = NULL;
    lv_obj_t *img = NULL;
    if (bsp_display_lock(0)) {
        scr = lv_obj_create(NULL);
        lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), 0);
        lv_obj_set_style_pad_all(scr, 0, 0);
        img = lv_image_create(scr);
        lv_obj_set_pos(img, 0, 0);
        lv_image_set_src(img, &img_dsc);
        lv_screen_load(scr);
        bsp_display_unlock();
    }

    jpeg_decode_cfg_t dec_cfg = {
        .output_format = JPEG_DECODE_OUT_FORMAT_RGB565,
        .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,
        .conv_std = JPEG_YUV_RGB_CONV_STD_BT601,
    };

    ESP_LOGI(TAG, "Playing boot movie (%s, %u KB)", src_name, (unsigned)(mjpeg_len / 1024));

    size_t pos = 0;
    const uint8_t *fptr = NULL;
    size_t flen = 0;
    int played = 0;
    int64_t t_start = esp_timer_get_time();

    while (find_next_jpeg(mjpeg, mjpeg_len, &pos, &fptr, &flen)) {
        /* Allow user to skip after 250ms by pressing Button 1 or top wheel button */
        if (played > 6 && (gpio_get_level(BSP_BUTTON_1_IO) == 0 || gpio_get_level(BSP_ENCODER_PRESS) == 0)) {
            ESP_LOGI(TAG, "Boot movie skipped at frame %d", played);
            break;
        }
        if (flen > in_cap) continue;

        int64_t f_t0 = esp_timer_get_time();
        jpeg_decode_picture_info_t info = {0};
        if (jpeg_decoder_get_info(fptr, (uint32_t)flen, &info) != ESP_OK ||
            info.width == 0 || info.height == 0 ||
            info.width > BOOT_DEC_OUT_MAX_W || info.height > BOOT_DEC_OUT_MAX_H) {
            continue;
        }

        memcpy(in_buf, fptr, flen);
        uint32_t out_sz = 0;
        if (jpeg_decoder_process(dec, &dec_cfg, in_buf, (uint32_t)flen, out_buf, (uint32_t)out_cap, &out_sz) == ESP_OK) {
            uint32_t stride_px = (info.width + 15) & ~15U;
            if (out_sz == info.width * info.height * 2) stride_px = info.width;

            if (bsp_display_lock(50)) {
                copy_or_fit_240((const uint16_t *)out_buf, info.width, info.height, stride_px, lcd_buf);
                lv_obj_invalidate(img);
                bsp_display_unlock();
            }
            played++;
        }

        int64_t elapsed = esp_timer_get_time() - f_t0;
        if (elapsed < BOOT_TARGET_FRAME_US) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)((BOOT_TARGET_FRAME_US - elapsed) / 1000LL)));
        }
    }

    int64_t total_ms = (esp_timer_get_time() - t_start) / 1000LL;
    ESP_LOGI(TAG, "Boot movie finished (%d frames in %lld ms)", played, (long long)total_ms);

    /* Switch to an empty black screen before freeing lcd_buf so LVGL never reads freed memory */
    if (bsp_display_lock(0)) {
        lv_obj_t *blank = lv_obj_create(NULL);
        lv_obj_set_style_bg_color(blank, lv_color_hex(0x000000), 0);
        lv_screen_load(blank);
        if (scr) lv_obj_delete(scr);
        bsp_display_unlock();
    }

    jpeg_del_decoder_engine(dec);
    free(in_buf);
    free(out_buf);
    free(lcd_buf);
    free(heap_mjpeg);
}

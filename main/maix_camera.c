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
#include <unistd.h>

#include "bsp/esp32_p4_eye.h"
#include "driver/jpeg_encode.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "esp_video_device.h"

#ifndef MAP_FAILED
#define MAP_FAILED ((void *)-1)
#endif

static const char *TAG = "maix_cam";

#define CAM_MMAP_BUFS       2
#define CAM_JPEG_MAX_BYTES  (192 * 1024)

static maix_cam_status_t s_st = {
    .zoom = 1.0f,
    .status = "Initializing MIPI-CSI...",
};

static SemaphoreHandle_t s_frame_lock = NULL;
static SemaphoreHandle_t s_jpg_lock = NULL;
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

static FILE *s_rec_file = NULL;
static uint32_t s_photo_idx = 0;
static uint32_t s_vid_idx = 0;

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

static void crop_scale_rgb565(const uint16_t *src, uint16_t sw, uint16_t sh,
                              uint16_t *dst, uint16_t dw, uint16_t dh,
                              float zoom, bool hflip, bool vflip)
{
    if (zoom < 1.0f) zoom = 1.0f;
    if (zoom > 4.0f) zoom = 4.0f;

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

    int x0 = (int)((sw - cw) * 0.5f);
    int y0 = (int)((sh - ch) * 0.5f);
    int icw = (int)cw;
    int ich = (int)ch;
    if (icw < 16) icw = 16;
    if (ich < 16) ich = 16;

    for (uint16_t y = 0; y < dh; y++) {
        uint16_t dy = vflip ? (uint16_t)(dh - 1 - y) : y;
        int sy = y0 + (int)(((uint32_t)dy * (uint32_t)ich) / dh);
        if (sy < 0) sy = 0;
        if (sy >= sh) sy = sh - 1;
        const uint16_t *srow = src + (size_t)sy * sw;
        uint16_t *drow = dst + (size_t)y * dw;
        for (uint16_t x = 0; x < dw; x++) {
            uint16_t dx = hflip ? (uint16_t)(dw - 1 - x) : x;
            int sx = x0 + (int)(((uint32_t)dx * (uint32_t)icw) / dw);
            if (sx < 0) sx = 0;
            if (sx >= sw) sx = sw - 1;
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

    int64_t fps_t0 = esp_timer_get_time();
    uint32_t fps_frames = 0;

    while (1) {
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
                              s_st.zoom, s_st.hflip, s_st.vflip);
            s_raw_seq++;
            s_st.frame_count++;
            xSemaphoreGive(s_frame_lock);
        }

        ioctl(fd, VIDIOC_QBUF, &b);

        fps_frames++;
        int64_t now = esp_timer_get_time();
        if (now - fps_t0 >= 1000000) {
            s_st.fps = (float)fps_frames * 1000000.0f / (float)(now - fps_t0);
            fps_frames = 0;
            fps_t0 = now;
        }
    }
}

esp_err_t maix_cam_init(void)
{
    if (s_frame_lock) return ESP_OK;
    s_frame_lock = xSemaphoreCreateMutex();
    s_jpg_lock = xSemaphoreCreateMutex();
    s_raw_frame = (uint16_t *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, sizeof(uint16_t),
                                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_raw_frame) return ESP_ERR_NO_MEM;

    maix_cfg_t *cfg = maix_cfg_get();
    s_st.hflip = cfg->hflip;
    s_st.vflip = cfg->vflip;

    init_hw_jpeg();
    xTaskCreatePinnedToCore(cam_capture_task, "maix_cam", 6144, NULL, 6, NULL, 0);
    return ESP_OK;
}

void maix_cam_get_status(maix_cam_status_t *out)
{
    if (out) *out = s_st;
}

void maix_cam_set_zoom(float zoom)
{
    if (zoom < 1.0f) zoom = 1.0f;
    if (zoom > 4.0f) zoom = 4.0f;
    s_st.zoom = zoom;
}

float maix_cam_get_zoom(void) { return s_st.zoom; }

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
        crop_scale_rgb565(s_raw_frame, MAIX_CAM_W, MAIX_CAM_H, dst, w, h, 1.0f, false, false);
    }
    xSemaphoreGive(s_frame_lock);
    return s_raw_seq > 0;
}

void maix_cam_publish_display_frame(const uint16_t *rgb565, uint16_t w, uint16_t h)
{
    if (!rgb565 || !s_jpg_enc || !s_jpg_in || !s_jpg_out || !s_latest_jpg) return;

    /* Rate-limit HW JPEG encoding to ~20 fps to leave plenty of PSRAM bandwidth for AI/LCD */
    int64_t now = esp_timer_get_time();
    if (!s_st.recording && (now - s_last_jpg_us) < 48000) return;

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

            if (s_st.recording && s_rec_file) {
                /* Write simple multipart MJPEG stream file (.mjpeg) playable in VLC/FFmpeg */
                fwrite(s_jpg_out, 1, out_len, s_rec_file);
                s_st.rec_frames++;
                if ((s_st.rec_frames & 15) == 0) fflush(s_rec_file);
            }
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

esp_err_t maix_cam_capture_photo(char *out_path, size_t out_path_len)
{
    if (!s_jpg_lock || !s_latest_jpg) return ESP_ERR_INVALID_STATE;
    char path[96];
    s_photo_idx++;
    if (maix_hw_sd_mounted()) {
        snprintf(path, sizeof(path), "%s/captures/img_%04lu.jpg", MAIX_SD_ROOT, (unsigned long)s_photo_idx);
    } else {
        snprintf(path, sizeof(path), "%s/img_%04lu.jpg", MAIX_SPIFFS_ROOT, (unsigned long)s_photo_idx);
    }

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
                    ESP_LOGI(TAG, "Saved photo %s (%u bytes)", path, (unsigned)s_latest_jpg_len);
                }
            }
        }
        xSemaphoreGive(s_jpg_lock);
    }
    return err;
}

esp_err_t maix_cam_record_toggle(char *out_path, size_t out_path_len)
{
    if (!s_jpg_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_jpg_lock, portMAX_DELAY);
    if (s_st.recording) {
        if (s_rec_file) {
            fclose(s_rec_file);
            s_rec_file = NULL;
        }
        s_st.recording = false;
        ESP_LOGI(TAG, "Stopped video recording (%lu frames)", (unsigned long)s_st.rec_frames);
        xSemaphoreGive(s_jpg_lock);
        return ESP_OK;
    }

    s_vid_idx++;
    char path[96];
    if (maix_hw_sd_mounted()) {
        snprintf(path, sizeof(path), "%s/recordings/vid_%04lu.mjpeg", MAIX_SD_ROOT, (unsigned long)s_vid_idx);
    } else {
        snprintf(path, sizeof(path), "%s/vid_%04lu.mjpeg", MAIX_SPIFFS_ROOT, (unsigned long)s_vid_idx);
    }
    s_rec_file = fopen(path, "wb");
    if (!s_rec_file) {
        xSemaphoreGive(s_jpg_lock);
        return ESP_FAIL;
    }
    s_st.recording = true;
    s_st.rec_frames = 0;
    strncpy(s_st.last_file, path, sizeof(s_st.last_file) - 1);
    if (out_path && out_path_len > 0) {
        strncpy(out_path, path, out_path_len - 1);
        out_path[out_path_len - 1] = '\0';
    }
    ESP_LOGI(TAG, "Started video recording: %s", path);
    xSemaphoreGive(s_jpg_lock);
    return ESP_OK;
}

bool maix_cam_is_recording(void) { return s_st.recording; }

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_SPIFFS_ROOT   "/spiffs"
#define MAIX_SD_ROOT       "/sdcard"

typedef struct {
    char wifi_ssid[33];
    char wifi_pass[65];
    char ap_ssid[33];
    char ap_pass[65];
    uint8_t brightness;
    bool led_on;
    bool hflip;
    bool vflip;
    uint8_t blob_preset;
} maix_cfg_t;

typedef void (*maix_back_btn_cb_t)(bool long_press);

esp_err_t maix_hw_init(lv_display_t **out_disp);
void maix_hw_register_back_btn_cb(maix_back_btn_cb_t cb);

bool maix_hw_sd_mounted(void);
bool maix_hw_spiffs_mounted(void);
const char *maix_hw_storage_root(void);

esp_err_t maix_hw_set_brightness(int percent);
int maix_hw_get_brightness(void);

esp_err_t maix_hw_set_led(bool on);
bool maix_hw_get_led(void);
esp_err_t maix_hw_set_led_pct(int percent);
int maix_hw_get_led_pct(void);
int maix_hw_cycle_led_pct(void);

int maix_hw_battery_mv(void);
int maix_hw_battery_pct(void);

/* Onboard PDM microphone */
esp_err_t maix_hw_mic_init(void);
bool maix_hw_mic_ready(void);
int maix_hw_mic_read(int16_t *samples, size_t max_samples);
float maix_hw_mic_rms(int16_t *waveform_out, size_t waveform_len);
esp_err_t maix_hw_mic_record_wav(const char *path, uint32_t duration_ms);

/* NVS persistent configuration */
void maix_cfg_load(maix_cfg_t *cfg);
esp_err_t maix_cfg_save(const maix_cfg_t *cfg);
maix_cfg_t *maix_cfg_get(void);

/* Ensure default scripts/folders exist on SPIFFS / SD */
void maix_hw_seed_default_scripts(void);

#ifdef __cplusplus
}
#endif

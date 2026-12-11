#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool active;
    bool image_mode;
    int source_idx;           /* Image: 0=Live Cam, 1..4=Preset; Text: 0..3=Preset, 4=Custom */
    char key[25];
    char tx_msg[65];
    char rx_msg[65];
    char status[80];
    char wav_path[96];
    uint32_t wav_bytes;
    float wav_dur_s;
    int peak_freq_hz;
    float noise_rms;
    uint32_t rx_text_ok;
    uint32_t rx_img_ok;
    uint32_t rx_bad_key;
    uint8_t rx_chunk_mask;
    uint8_t tx_pixels[24 * 24];
    uint8_t rx_pixels[24 * 24];
} maix_sonic_state_t;

esp_err_t maix_sonic_init(void);
void maix_sonic_set_app_active(bool active);
bool maix_sonic_is_app_active(void);

/* Hardware UI actions */
void maix_sonic_toggle_mode(char *toast, size_t toast_cap);
void maix_sonic_step_source(int delta, char *toast, size_t toast_cap);
void maix_sonic_cycle_key(char *toast, size_t toast_cap);
esp_err_t maix_sonic_encrypt_to_wav(char *toast, size_t toast_cap);
void maix_sonic_trigger_loopback(char *toast, size_t toast_cap);

/* Web API helpers */
void maix_sonic_set_text_and_key(const char *msg, const char *key, int force_image_mode);
void maix_sonic_get_state(maix_sonic_state_t *out);
bool maix_sonic_copy_wav_bytes(uint8_t **out_buf, size_t *out_len);

/* Renders 320x240 UI frame (visible 240x240 LCD crop is x=40..279, y=0..215).
 * Pass latest 320x240 RGB565 camera frame in cam_320x240 (may be modified in-place as output). */
void maix_sonic_render_frame(uint16_t *fb_320x240, char *hud_out, size_t hud_cap);

#ifdef __cplusplus
}
#endif

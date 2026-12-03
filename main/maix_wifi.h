#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool initialized;
    bool sta_connected;
    bool ap_active;
    bool ap_enabled;
    char sta_ip[20];
    char ap_ip[20];
    char ssid[33];
    char ap_ssid[33];
    int8_t rssi;
    char status[64];
} maix_wifi_status_t;

typedef struct {
    char ssid[33];
    int8_t rssi;
    uint8_t authmode;
} maix_wifi_ap_t;

void maix_wifi_start_async(void);
void maix_wifi_get_status(maix_wifi_status_t *out);
const char *maix_wifi_best_ip(void);
esp_err_t maix_wifi_connect(const char *ssid, const char *pass, bool save_nvs);
int maix_wifi_scan(maix_wifi_ap_t *out_aps, int max_aps);
esp_err_t maix_wifi_set_ap_enabled(bool enable);
bool maix_wifi_is_ap_enabled(void);

#ifdef __cplusplus
}
#endif

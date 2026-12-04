#include "maix_wifi.h"
#include "maix_ble.h"
#include "maix_hw.h"
#include "maix_usb.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "maix_wifi";

static SemaphoreHandle_t s_lock = NULL;
static maix_wifi_status_t s_st = {
    .ap_enabled = true,
    .status = "Starting ESP32-C6 Wi-Fi 6...",
    .ap_ip = "192.168.4.1",
};
static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif = NULL;
static int s_retry_cnt = 0;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) {
            if (s_st.ssid[0] != '\0') {
                esp_wifi_connect();
            }
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.sta_connected = false;
            s_st.sta_ip[0] = '\0';
            if (s_st.ssid[0] != '\0' && s_retry_cnt < 5) {
                s_retry_cnt++;
                snprintf(s_st.status, sizeof(s_st.status), "Reconnect %.24s (%d/5)", s_st.ssid, s_retry_cnt);
                xSemaphoreGive(s_lock);
                esp_wifi_connect();
                return;
            }
            snprintf(s_st.status, sizeof(s_st.status), "AP: %.24s (192.168.4.1)", s_st.ap_ssid);
            xSemaphoreGive(s_lock);
        } else if (id == WIFI_EVENT_AP_START) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.ap_active = true;
            strlcpy(s_st.ap_ip, "192.168.4.1", sizeof(s_st.ap_ip));
            if (!s_st.sta_connected) {
                snprintf(s_st.status, sizeof(s_st.status), "AP: %.24s (192.168.4.1)", s_st.ap_ssid);
            }
            xSemaphoreGive(s_lock);
        } else if (id == WIFI_EVENT_AP_STOP) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.ap_active = false;
            if (!s_st.sta_connected) {
                snprintf(s_st.status, sizeof(s_st.status), "Hotspot OFF");
            }
            xSemaphoreGive(s_lock);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_retry_cnt = 0;
        s_st.sta_connected = true;
        snprintf(s_st.sta_ip, sizeof(s_st.sta_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        snprintf(s_st.status, sizeof(s_st.status), "STA: %s", s_st.sta_ip);
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "STA connected IP=%s", s_st.sta_ip);
    }
}

static void wifi_init_task(void *arg)
{
    (void)arg;
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "event_loop: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    s_sta_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();
    (void)s_sta_netif;
    (void)s_ap_netif;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed (%s) — check ESP32-C6 co-processor", esp_err_to_name(err));
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_st.status, sizeof(s_st.status), "Wi-Fi init failed (%s)", esp_err_to_name(err));
        xSemaphoreGive(s_lock);
        maix_ble_start_async();
        vTaskDelete(NULL);
        return;
    }

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL);

    maix_cfg_t *mcfg = maix_cfg_get();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strlcpy(s_st.ap_ssid, mcfg->ap_ssid, sizeof(s_st.ap_ssid));
    strlcpy(s_st.ssid, mcfg->wifi_ssid, sizeof(s_st.ssid));
    xSemaphoreGive(s_lock);

    wifi_config_t ap_cfg = {0};
    strlcpy((char *)ap_cfg.ap.ssid, mcfg->ap_ssid, sizeof(ap_cfg.ap.ssid));
    ap_cfg.ap.ssid_len = (uint8_t)strlen((char *)ap_cfg.ap.ssid);
    strlcpy((char *)ap_cfg.ap.password, mcfg->ap_pass, sizeof(ap_cfg.ap.password));
    ap_cfg.ap.channel = 6;
    ap_cfg.ap.max_connection = 4;
    ap_cfg.ap.authmode = strlen(mcfg->ap_pass) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    wifi_config_t sta_cfg = {0};
    if (mcfg->wifi_ssid[0] != '\0') {
        strlcpy((char *)sta_cfg.sta.ssid, mcfg->wifi_ssid, sizeof(sta_cfg.sta.ssid));
        strlcpy((char *)sta_cfg.sta.password, mcfg->wifi_pass, sizeof(sta_cfg.sta.password));
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }

    bool want_ap = s_st.ap_enabled;
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(want_ap ? WIFI_MODE_APSTA : WIFI_MODE_STA));
    if (want_ap) {
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    }
    if (mcfg->wifi_ssid[0] != '\0') {
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    }
    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start failed: %s", esp_err_to_name(err));
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_st.status, sizeof(s_st.status), "Wi-Fi start err: %s", esp_err_to_name(err));
        xSemaphoreGive(s_lock);
        vTaskDelete(NULL);
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.initialized = true;
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "Wi-Fi 6 APSTA ready: SoftAP=%s (192.168.4.1), STA=%s", mcfg->ap_ssid,
             mcfg->wifi_ssid[0] ? mcfg->wifi_ssid : "<none>");
    maix_ble_start_async();
    vTaskDelete(NULL);
}

void maix_wifi_start_async(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(wifi_init_task, "maix_wifi", 6144, NULL, 4, NULL, 1);
}

void maix_wifi_get_status(maix_wifi_status_t *out)
{
    if (!out) return;
    if (!s_lock) {
        *out = s_st;
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_st.sta_connected) {
        wifi_ap_record_t rec;
        if (esp_wifi_sta_get_ap_info(&rec) == ESP_OK) {
            s_st.rssi = rec.rssi;
        }
    }
    *out = s_st;
    xSemaphoreGive(s_lock);
}

const char *maix_wifi_best_ip(void)
{
    if (maix_usb_is_lan_up()) return MAIX_USB_LAN_IP;
    if (s_st.sta_connected && s_st.sta_ip[0]) return s_st.sta_ip;
    if (s_st.ap_active) return s_st.ap_ip;
    if (maix_usb_is_lan_enabled()) return MAIX_USB_LAN_IP;
    return "0.0.0.0";
}

esp_err_t maix_wifi_connect(const char *ssid, const char *pass, bool save_nvs)
{
    if (!ssid || !ssid[0]) return ESP_ERR_INVALID_ARG;
    if (!s_st.initialized) return ESP_ERR_INVALID_STATE;

    wifi_config_t sta_cfg = {0};
    strncpy((char *)sta_cfg.sta.ssid, ssid, sizeof(sta_cfg.sta.ssid) - 1);
    if (pass) strncpy((char *)sta_cfg.sta.password, pass, sizeof(sta_cfg.sta.password) - 1);
    sta_cfg.sta.threshold.authmode = WIFI_AUTH_OPEN;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    strncpy(s_st.ssid, ssid, sizeof(s_st.ssid) - 1);
    s_retry_cnt = 0;
    snprintf(s_st.status, sizeof(s_st.status), "Connecting %s...", ssid);
    xSemaphoreGive(s_lock);

    if (save_nvs) {
        maix_cfg_t *mcfg = maix_cfg_get();
        strncpy(mcfg->wifi_ssid, ssid, sizeof(mcfg->wifi_ssid) - 1);
        strncpy(mcfg->wifi_pass, pass ? pass : "", sizeof(mcfg->wifi_pass) - 1);
        maix_cfg_save(mcfg);
    }

    esp_wifi_disconnect();
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
    if (err != ESP_OK) return err;
    return esp_wifi_connect();
}

int maix_wifi_scan(maix_wifi_ap_t *out_aps, int max_aps)
{
    if (!s_st.initialized || !out_aps || max_aps <= 0) return 0;
    wifi_scan_config_t sc = {.show_hidden = false};
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) return 0;
    uint16_t n = (uint16_t)max_aps;
    wifi_ap_record_t *recs = calloc(n, sizeof(wifi_ap_record_t));
    if (!recs) return 0;
    esp_wifi_scan_get_ap_records(&n, recs);
    for (uint16_t i = 0; i < n; i++) {
        strncpy(out_aps[i].ssid, (const char *)recs[i].ssid, 32);
        out_aps[i].ssid[32] = '\0';
        out_aps[i].rssi = recs[i].rssi;
        out_aps[i].authmode = (uint8_t)recs[i].authmode;
    }
    free(recs);
    return (int)n;
}

esp_err_t maix_wifi_set_ap_enabled(bool enable)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.ap_enabled = enable;
    bool inited = s_st.initialized;
    xSemaphoreGive(s_lock);

    if (!inited) return ESP_OK;

    if (enable) {
        maix_cfg_t *mcfg = maix_cfg_get();
        wifi_config_t ap_cfg = {0};
        strlcpy((char *)ap_cfg.ap.ssid, mcfg->ap_ssid, sizeof(ap_cfg.ap.ssid));
        ap_cfg.ap.ssid_len = (uint8_t)strlen((char *)ap_cfg.ap.ssid);
        strlcpy((char *)ap_cfg.ap.password, mcfg->ap_pass, sizeof(ap_cfg.ap.password));
        ap_cfg.ap.channel = 6;
        ap_cfg.ap.max_connection = 4;
        ap_cfg.ap.authmode = strlen(mcfg->ap_pass) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

        esp_err_t err = esp_wifi_set_mode(WIFI_MODE_APSTA);
        if (err != ESP_OK) return err;
        err = esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
        if (err != ESP_OK) return err;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.ap_active = true;
        strlcpy(s_st.ap_ip, "192.168.4.1", sizeof(s_st.ap_ip));
        if (!s_st.sta_connected) {
            snprintf(s_st.status, sizeof(s_st.status), "AP: %.24s (192.168.4.1)", s_st.ap_ssid);
        }
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "WLAN Hotspot ON (%s @ 192.168.4.1)", mcfg->ap_ssid);
        return ESP_OK;
    } else {
        esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
        if (err != ESP_OK) return err;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.ap_active = false;
        if (!s_st.sta_connected) {
            snprintf(s_st.status, sizeof(s_st.status), "Hotspot OFF");
        }
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "WLAN Hotspot OFF");
        return ESP_OK;
    }
}

bool maix_wifi_is_ap_enabled(void)
{
    return s_st.ap_enabled;
}

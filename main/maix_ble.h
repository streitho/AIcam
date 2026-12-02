#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_BLE_MAX_DEVS      24
#define MAIX_BLE_MAX_SERVICES  16

typedef struct {
    uint8_t addr[6];
    uint8_t addr_type;
    char addr_str[18];
    char name[36];
    int8_t rssi;
    uint16_t appearance;
    bool connectable;
    bool is_le_audio;
    bool is_hid;
    uint32_t last_seen_ms;
} maix_ble_dev_t;

typedef struct {
    bool initialized;
    bool synced;
    bool scanning;
    bool connecting;
    bool connected;
    bool encrypted;
    bool bonded;
    char own_addr[18];
    char status[64];
    char peer_name[36];
    char peer_addr[18];
    uint8_t peer_addr_type;
    int8_t peer_rssi;
    int battery_pct;        /* -1 if unknown, 0..100 */
    bool has_pacs;          /* 0x1850 Published Audio Capabilities (LE Audio) */
    bool has_ascs;          /* 0x184E Audio Stream Control (LE Audio) */
    bool has_vcs;           /* 0x184D Volume Control Service (LE Audio) */
    bool has_mcs;           /* 0x1848/0x1849 Media Control Service */
    bool has_hid;           /* 0x1812 HID over GATT */
    int vcs_volume;         /* -1 if unknown, 0..255 */
    bool vcs_mute;
    int service_count;
    char services[MAIX_BLE_MAX_SERVICES][40];
    int scan_count;
} maix_ble_status_t;

/* Start NimBLE host over esp_hosted VHCI (ESP32-C6 BLE 5.3 controller) asynchronously */
void maix_ble_start_async(void);

/* Query current BLE stack & connection status */
void maix_ble_get_status(maix_ble_status_t *out);

/* Copy up to max_devs scanned BLE devices (LE Audio & named devices prioritized) */
int maix_ble_get_devices(maix_ble_dev_t *out_devs, int max_devs);

/* Active BLE scan (duration_ms = 0 defaults to 8000ms) */
esp_err_t maix_ble_scan_start(uint32_t duration_ms);
esp_err_t maix_ble_scan_stop(void);

/* Connect to a BLE device by MAC string ("AA:BB:CC:DD:EE:FF") or by scan-list index */
esp_err_t maix_ble_connect(const char *addr_str, uint8_t addr_type);
esp_err_t maix_ble_connect_index(int index);
esp_err_t maix_ble_disconnect(void);

/* LE Audio Volume Control Service (VCS 0x184D) commands when supported by connected earphones */
esp_err_t maix_ble_set_volume(uint8_t vol_0_255);
esp_err_t maix_ble_volume_step(int delta);
esp_err_t maix_ble_toggle_mute(void);

#ifdef __cplusplus
}
#endif

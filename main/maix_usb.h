#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_P4_DISK_ROOT  "/p4disk"
#define MAIX_USB_LAN_IP    "192.168.7.1"

typedef struct {
    bool initialized;
    bool usb_attached;
    bool lan_enabled;
    bool lan_up;
    char lan_ip[20];
    bool drive_exposed;
    bool p4_drive_ready;
    bool sd_drive_ready;
    bool p4_local_mounted;
    bool sd_local_mounted;
    bool usb_host_mode;
    char status[64];
} maix_usb_status_t;

/* Initialize USB 2.0 High-Speed Data port (CDC-NCM USB-LAN + Dual-LUN MSC P4/SD Drives)
 * and mount local /p4disk and /sdcard filesystems. */
esp_err_t maix_usb_init(void);

/* Enable or disable USB-LAN tethering server (192.168.7.1 + DHCP server for Web IDE) */
esp_err_t maix_usb_set_lan_enabled(bool enable);
bool maix_usb_is_lan_enabled(void);
bool maix_usb_is_lan_up(void);

/* Switch P4 internal flash drive + microSD card between P4 local access and External USB Drives */
esp_err_t maix_usb_set_drive_mode(bool expose_to_usb);
bool maix_usb_is_drive_exposed(void);

/* Storage state helpers */
bool maix_usb_is_sd_local(void);
bool maix_usb_is_p4_local(void);

/* Dynamically switch USB 2.0 High-Speed OTG port between TinyUSB Device (LAN+Drive)
 * and ESP-IDF USB Host mode (for 60GHz MR60FDA2 Radar / CDC-ACM / USB-UART peripherals). */
esp_err_t maix_usb_acquire_host_phy(bool enable_host);
bool maix_usb_is_host_mode(void);

void maix_usb_get_status(maix_usb_status_t *out);

#ifdef __cplusplus
}
#endif

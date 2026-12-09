#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "mr60fda2_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_RADAR_HIST_LEN  120

typedef enum {
    MAIX_RADAR_SRC_NONE = 0,
    MAIX_RADAR_SRC_USB  = 1,
    MAIX_RADAR_SRC_UART = 2,
    MAIX_RADAR_SRC_WIFI = 3, /* ESPHome Native API (TCP :6053) over Wi-Fi */
} maix_radar_source_t;

typedef enum {
    MAIX_RADAR_VIEW_FUSION = 0, /* Live OV2710 Camera + 60GHz Radar HUD Fusion */
    MAIX_RADAR_VIEW_SCOPE  = 1, /* 180-deg Polar 60GHz Radar Scope */
    MAIX_RADAR_VIEW_CHARTS = 2, /* Live Telemetry Strip Charts */
    MAIX_RADAR_VIEW_COUNT  = 3,
} maix_radar_view_t;

typedef struct {
    bool                usb_host_enabled;
    bool                usb_host_pinned;
    bool                uart_enabled;
    bool                wifi_enabled;
    bool                wifi_join_ap;
    bool                connected;
    bool                streaming;
    maix_radar_source_t source;

    uint16_t            usb_vid;
    uint16_t            usb_pid;
    char                usb_serial[48];
    char                wifi_host[48];
    uint16_t            wifi_port;
    char                status[80];

    mr60_sample_t       sample;
    bool                fall_latched;
    float               fps_hz;
    int32_t             range_scale_cm; /* 150, 300, or 600 */
    int32_t             peak_lux;

    int16_t             h_dist[MAIX_RADAR_HIST_LEN];
    int16_t             h_vel[MAIX_RADAR_HIST_LEN];
    int16_t             h_energy[MAIX_RADAR_HIST_LEN];
    int16_t             h_lux[MAIX_RADAR_HIST_LEN];
    int16_t             h_mount[MAIX_RADAR_HIST_LEN];
    uint8_t             h_flags[MAIX_RADAR_HIST_LEN]; /* bit0=presence, bit1=fall */
    int                 h_head;
    int                 h_count;
} maix_radar_state_t;

/* Initialize background MR60FDA2 60GHz Radar worker task */
esp_err_t maix_radar_init(void);

/* Notify radar subsystem whether MAIX_APP_RADAR screen is active (auto-enables USB Host if not on UART/Wi-Fi) */
void maix_radar_set_app_active(bool active);

/* Pin/unpin USB Host Radar mode from Network & USB menu or Web IDE / MaixPy */
void maix_radar_set_usb_pinned(bool enable);
bool maix_radar_is_usb_pinned(void);
bool maix_radar_is_usb_active(void);

/* Optional direct GPIO UART connection (UART_NUM_1, e.g. 115200 8N1: ESPHome logs, Seeed binary, or $RAD) */
esp_err_t maix_radar_open_uart(int rx_pin, int tx_pin, int baud);
void maix_radar_close_uart(void);

/* Wi-Fi ESPHome Native API (:6053) connection (join_radar_ap=true joins "seeedstudio-mr60fda2" -> 192.168.4.1:6053) */
esp_err_t maix_radar_open_wifi(const char *host, uint16_t port, bool join_radar_ap);
void maix_radar_close_wifi(void);
bool maix_radar_is_wifi_enabled(void);

/* Force USB/Wi-Fi re-probe or clear latched fall alarm */
void maix_radar_request_reconnect(void);
void maix_radar_clear_fall(void);

/* Adjust polar scope / chart max range scale (150 <-> 300 <-> 600 cm) */
int maix_radar_step_scale(int delta);
int maix_radar_get_scale_cm(void);

/* Thread-safe state snapshot */
void maix_radar_get_state(maix_radar_state_t *out);

/* Render 60GHz Radar visualization onto 320x240 RGB565 frame (center 240x240 shown on P4-EYE LCD) */
void maix_radar_render_frame(uint16_t *fb_320x240, maix_radar_view_t view);

#ifdef __cplusplus
}
#endif

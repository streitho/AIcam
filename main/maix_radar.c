#include "maix_radar.h"
#include "maix_comm.h"
#include "maix_cv.h"
#include "maix_usb.h"
#include "maix_wifi.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb/usb_host.h"

static const char *TAG = "maix_radar";

#define RADAR_UART_NUM       UART_NUM_1
#define RADAR_COMM_CMD       0x18

static const int32_t k_scales_cm[3] = { 150, 300, 600 };

static SemaphoreHandle_t   s_lock = NULL;
static maix_radar_state_t  s_state;
static mr60_parser_t       s_parser;
static int64_t             s_last_frame_us = 0;
static int64_t             s_last_rx_us    = 0;
static int64_t             s_last_comm_us  = 0;
static int                 s_scale_idx     = 1; /* 300 cm default */

static volatile bool       s_app_active     = false;
static volatile bool       s_usb_pinned     = false;
static volatile bool       s_wifi_enabled   = false;
static volatile bool       s_wifi_join_ap   = false;
static volatile bool       s_reconnect_req  = false;
static volatile bool       s_uart_installed = false;

/* USB Host runtime state (owned exclusively by radar_worker_task) */
static bool                     s_host_installed = false;
static volatile bool            s_lib_task_run   = false;
static volatile bool            s_lib_task_alive = false;
static volatile bool            s_cli_task_run   = false;
static volatile bool            s_cli_task_alive = false;
static usb_host_client_handle_t s_client         = NULL;
static usb_device_handle_t      s_open_dev       = NULL;
static volatile uint32_t        s_usb_gen        = 0;
static volatile bool            s_dev_gone       = false;

typedef struct {
    SemaphoreHandle_t done;
    volatile bool     finished;
} xfer_sync_t;

static void ascii_from_usb_str(char *out, size_t cap, const usb_str_desc_t *sd)
{
    if (!cap) return;
    size_t k = 0;
    if (sd && sd->bLength >= 2) {
        int chars = (sd->bLength - 2) / 2;
        for (int i = 0; i < chars && k + 1 < cap; i++) {
            uint16_t c = sd->wData[i];
            out[k++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
        }
    }
    out[k] = '\0';
}

static void on_parsed_event_locked(mr60_event_t ev, maix_radar_source_t src)
{
    if (ev == MR60_EVT_NONE) return;
    int64_t now = esp_timer_get_time();
    s_last_rx_us = now;
    s_state.source = src;
    s_state.connected = true;

    /* Automatically remember C6's LAN IP if reported in ESPHome Wi-Fi logs over USB/UART */
    if (s_state.sample.node_ip[0] &&
        strcmp(s_state.sample.node_ip, MR60_ESPHOME_DEFAULT_AP_IP) != 0 &&
        (s_state.wifi_host[0] == '\0' || strcmp(s_state.wifi_host, MR60_ESPHOME_DEFAULT_AP_IP) == 0)) {
        snprintf(s_state.wifi_host, sizeof(s_state.wifi_host), "%s", s_state.sample.node_ip);
    }

    if (ev == MR60_EVT_ID) {
        if (s_state.sample.identified) {
            s_state.streaming = true;
        }
        return;
    }
    if (ev != MR60_EVT_RAD) return;

    if (s_last_frame_us > 0 && now > s_last_frame_us) {
        float dt = (float)(now - s_last_frame_us) * 1e-6f;
        /* Ignore <40ms initial state burst spacing */
        if (dt > 0.040f && dt < 5.0f) {
            float inst = 1.0f / dt;
            s_state.fps_hz = (s_state.fps_hz <= 0.05f) ? inst : (s_state.fps_hz * 0.75f + inst * 0.25f);
        }
    }
    s_last_frame_us = now;
    s_state.streaming = true;

    if (s_state.sample.fall) {
        s_state.fall_latched = true;
    }
    if (s_state.sample.lux > s_state.peak_lux) {
        s_state.peak_lux = s_state.sample.lux;
    }

    int idx = s_state.h_head;
    s_state.h_dist[idx]   = (int16_t)MR60_Clamp(s_state.sample.dist_cm, 0, 30000);
    s_state.h_vel[idx]    = (int16_t)MR60_Clamp(s_state.sample.vel_cms, -30000, 30000);
    s_state.h_energy[idx] = (int16_t)MR60_Clamp(s_state.sample.energy, 0, 30000);
    s_state.h_lux[idx]    = (int16_t)MR60_Clamp(s_state.sample.lux, 0, 30000);
    s_state.h_mount[idx]  = (int16_t)MR60_Clamp(
        s_state.sample.install_height_cm > 0 ? s_state.sample.install_height_cm : 260, 0, 1000);
    s_state.h_flags[idx]  = (uint8_t)((s_state.sample.presence ? 1 : 0) |
                                      (s_state.sample.fall ? 2 : 0));
    s_state.h_head = (idx + 1) % MAIX_RADAR_HIST_LEN;
    if (s_state.h_count < MAIX_RADAR_HIST_LEN) s_state.h_count++;

    /* Broadcast CommProtocol telemetry at ~5 Hz (or immediately on fall / ESPHome edge) */
    if (s_state.sample.fall || s_state.sample.proto != MR60_PROTO_CUSTOM_RAD ||
        (now - s_last_comm_us) >= 200000LL) {
        s_last_comm_us = now;
        char msg[96];
        snprintf(msg, sizeof(msg), "RADAR:%d,%d,%ld,%ld,%ld,%ld",
                 (int)s_state.sample.presence,
                 (int)s_state.sample.fall,
                 (long)s_state.sample.dist_cm,
                 (long)s_state.sample.vel_cms,
                 (long)s_state.sample.energy,
                 (long)s_state.sample.lux);
        maix_comm_report_text(RADAR_COMM_CMD, msg);
    }
}

/* ── ESP-IDF USB Host Stack Lifecycle & Synchronous Transfer Helpers ───── */

static void usb_lib_daemon_task(void *arg)
{
    (void)arg;
    s_lib_task_alive = true;
    while (s_lib_task_run) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(pdMS_TO_TICKS(40), &flags);
    }
    s_lib_task_alive = false;
    vTaskDelete(NULL);
}

static void usb_client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    (void)arg;
    if (!msg) return;
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        s_usb_gen++;
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        s_usb_gen++;
        if (s_open_dev && msg->dev_gone.dev_hdl == s_open_dev) {
            s_dev_gone = true;
        }
    }
}

static void usb_client_pump_task(void *arg)
{
    (void)arg;
    s_cli_task_alive = true;
    while (s_cli_task_run && s_client) {
        usb_host_client_handle_events(s_client, pdMS_TO_TICKS(40));
    }
    s_cli_task_alive = false;
    vTaskDelete(NULL);
}

static esp_err_t start_usb_host_stack(void)
{
    if (s_host_installed) return ESP_OK;

    esp_err_t err = maix_usb_acquire_host_phy(true);
    if (err != ESP_OK) return err;

    usb_host_config_t hcfg = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    err = usb_host_install(&hcfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install failed: %s", esp_err_to_name(err));
        maix_usb_acquire_host_phy(false);
        return err;
    }

    s_lib_task_run = true;
    if (xTaskCreatePinnedToCore(usb_lib_daemon_task, "mr60_usblib", 4096, NULL, 6, NULL, 0) != pdPASS) {
        s_lib_task_run = false;
        usb_host_uninstall();
        maix_usb_acquire_host_phy(false);
        return ESP_ERR_NO_MEM;
    }

    usb_host_client_config_t ccfg = {
        .is_synchronous = false,
        .max_num_event_msg = 8,
        .async = {
            .client_event_callback = usb_client_event_cb,
            .callback_arg = NULL,
        },
    };
    err = usb_host_client_register(&ccfg, &s_client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register failed: %s", esp_err_to_name(err));
        s_lib_task_run = false;
        while (s_lib_task_alive) vTaskDelay(pdMS_TO_TICKS(10));
        usb_host_uninstall();
        maix_usb_acquire_host_phy(false);
        return err;
    }

    s_cli_task_run = true;
    if (xTaskCreatePinnedToCore(usb_client_pump_task, "mr60_usbcli", 4096, NULL, 6, NULL, 0) != pdPASS) {
        s_cli_task_run = false;
        usb_host_client_deregister(s_client);
        s_client = NULL;
        s_lib_task_run = false;
        while (s_lib_task_alive) vTaskDelay(pdMS_TO_TICKS(10));
        usb_host_uninstall();
        maix_usb_acquire_host_phy(false);
        return ESP_ERR_NO_MEM;
    }

    s_usb_gen++;
    s_host_installed = true;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.usb_host_enabled = true;
    snprintf(s_state.status, sizeof(s_state.status), "USB Host ready: plug MR60FDA2");
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "USB Host mode active on ESP32-P4-EYE USB 2.0 OTG port");
    return ESP_OK;
}

static void stop_usb_host_stack(void)
{
    if (!s_host_installed) return;

    s_cli_task_run = false;
    for (int i = 0; i < 30 && s_cli_task_alive; i++) vTaskDelay(pdMS_TO_TICKS(10));
    if (s_client) {
        usb_host_client_deregister(s_client);
        s_client = NULL;
    }

    usb_host_lib_set_root_port_power(false);
    s_lib_task_run = false;
    for (int i = 0; i < 30 && s_lib_task_alive; i++) vTaskDelay(pdMS_TO_TICKS(10));

    for (int i = 0; i < 20; i++) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(pdMS_TO_TICKS(15), &flags);
        usb_host_lib_info_t li = {0};
        if (usb_host_lib_info(&li) == ESP_OK && li.num_devices == 0 && li.num_clients == 0) {
            break;
        }
    }

    esp_err_t err = usb_host_uninstall();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "usb_host_uninstall: %s", esp_err_to_name(err));
    }
    s_host_installed = false;

    maix_usb_acquire_host_phy(false);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.usb_host_enabled = false;
    if (!s_uart_installed && !s_wifi_enabled) {
        s_state.connected = false;
        s_state.streaming = false;
        s_state.fps_hz = 0.0f;
        s_state.source = MAIX_RADAR_SRC_NONE;
        snprintf(s_state.status, sizeof(s_state.status), "USB Device mode (LAN+Drive)");
    }
    xSemaphoreGive(s_lock);
}

static void on_xfer_done(usb_transfer_t *t)
{
    xfer_sync_t *sync = (xfer_sync_t *)t->context;
    if (sync) {
        sync->finished = true;
        xSemaphoreGive(sync->done);
    }
}

static esp_err_t usb_ctrl_req(usb_device_handle_t dev, uint8_t bmReqType, uint8_t bReq,
                              uint16_t wVal, uint16_t wIdx, void *data, uint16_t wLen,
                              uint32_t timeout_ms)
{
    usb_transfer_t *t = NULL;
    if (usb_host_transfer_alloc(sizeof(usb_setup_packet_t) + wLen, 0, &t) != ESP_OK) {
        return ESP_ERR_NO_MEM;
    }
    xfer_sync_t sync = { .done = xSemaphoreCreateBinary(), .finished = false };
    if (!sync.done) {
        usb_host_transfer_free(t);
        return ESP_ERR_NO_MEM;
    }

    usb_setup_packet_t *sp = (usb_setup_packet_t *)t->data_buffer;
    sp->bmRequestType = bmReqType;
    sp->bRequest = bReq;
    sp->wValue = wVal;
    sp->wIndex = wIdx;
    sp->wLength = wLen;
    if (!(bmReqType & 0x80) && wLen && data) {
        memcpy(t->data_buffer + sizeof(usb_setup_packet_t), data, wLen);
    }
    t->num_bytes = sizeof(usb_setup_packet_t) + wLen;
    t->bEndpointAddress = 0;
    t->device_handle = dev;
    t->callback = on_xfer_done;
    t->context = &sync;
    t->timeout_ms = timeout_ms;

    esp_err_t err = usb_host_transfer_submit_control(s_client, t);
    if (err == ESP_OK) {
        if (xSemaphoreTake(sync.done, pdMS_TO_TICKS(timeout_ms + 100)) == pdTRUE &&
            t->status == USB_TRANSFER_STATUS_COMPLETED) {
            if ((bmReqType & 0x80) && wLen && data) {
                int got = t->actual_num_bytes - (int)sizeof(usb_setup_packet_t);
                if (got > 0) memcpy(data, t->data_buffer + sizeof(usb_setup_packet_t), (size_t)(got < wLen ? got : wLen));
            }
        } else {
            err = ESP_ERR_TIMEOUT;
        }
    }

    vSemaphoreDelete(sync.done);
    usb_host_transfer_free(t);
    return err;
}

static bool configure_usb_serial_dev(usb_device_handle_t dev, const mr60_usb_eps_t *eps, uint32_t baud)
{
    if (eps->ctrl_if >= 0 && eps->ctrl_if != eps->data_if) {
        usb_host_interface_claim(s_client, dev, (uint8_t)eps->ctrl_if, 0);
    }
    if (usb_host_interface_claim(s_client, dev, (uint8_t)eps->data_if, 0) != ESP_OK) {
        if (eps->ctrl_if >= 0 && eps->ctrl_if != eps->data_if) {
            usb_host_interface_release(s_client, dev, (uint8_t)eps->ctrl_if);
        }
        return false;
    }

    if (eps->kind == MR60_USB_CDC && eps->ctrl_if >= 0) {
        uint8_t lc[7] = {
            (uint8_t)(baud & 0xFF), (uint8_t)((baud >> 8) & 0xFF),
            (uint8_t)((baud >> 16) & 0xFF), (uint8_t)((baud >> 24) & 0xFF),
            0, 0, 8
        };
        usb_ctrl_req(dev, 0x21, 0x20, 0x0000, (uint16_t)eps->ctrl_if, lc, 7, 500);
        /* DTR=1, RTS=0 (0x0001): enables XIAO ESP32-C6 USB-Serial-JTAG TX without reset */
        usb_ctrl_req(dev, 0x21, 0x22, 0x0001, (uint16_t)eps->ctrl_if, NULL, 0, 500);
    } else if (eps->kind == MR60_USB_CH34X) {
        uint8_t tmp[2] = {0};
        usb_ctrl_req(dev, 0xC0, 0x5F, 0, 0, tmp, 2, 500);
        usb_ctrl_req(dev, 0x40, 0xA1, 0, 0, NULL, 0, 500);
        uint32_t factor = 1532620800u / baud;
        uint8_t div = 3;
        while (factor > 0xFFF0 && div > 0) { factor >>= 3; div--; }
        factor = 0x10000 - factor;
        usb_ctrl_req(dev, 0x40, 0x9A, 0x1312, (uint16_t)((factor & 0xFF00) | 0x80 | div), NULL, 0, 500);
        usb_ctrl_req(dev, 0x40, 0x9A, 0x0F2C, (uint16_t)(factor & 0x00FF), NULL, 0, 500);
        usb_ctrl_req(dev, 0x40, 0x9A, 0x2518, 0x00C3, NULL, 0, 500);
        usb_ctrl_req(dev, 0x40, 0xA4, 0x00DF, 0, NULL, 0, 500);
    } else if (eps->kind == MR60_USB_CP210X) {
        uint32_t b = baud;
        usb_ctrl_req(dev, 0x41, 0x00, 0x0001, (uint16_t)eps->data_if, NULL, 0, 500);
        usb_ctrl_req(dev, 0x41, 0x1E, 0x0000, (uint16_t)eps->data_if, &b, 4, 500);
        usb_ctrl_req(dev, 0x41, 0x03, 0x0800, (uint16_t)eps->data_if, NULL, 0, 500);
        usb_ctrl_req(dev, 0x41, 0x07, 0x0301, (uint16_t)eps->data_if, NULL, 0, 500);
    } else if (eps->kind == MR60_USB_FTDI) {
        uint32_t div = 3000000u / baud;
        usb_ctrl_req(dev, 0x40, 0x00, 0, 0, NULL, 0, 500);
        usb_ctrl_req(dev, 0x40, 0x04, 0x0008, 0, NULL, 0, 500);
        usb_ctrl_req(dev, 0x40, 0x03, (uint16_t)(div & 0xFFFF), (uint16_t)(div >> 16), NULL, 0, 500);
        usb_ctrl_req(dev, 0x40, 0x01, 0x0101, 0, NULL, 0, 500);
    }
    return true;
}

static void release_and_close_usb_dev(usb_device_handle_t dev, const mr60_usb_eps_t *eps)
{
    if (!dev || !s_client) return;
    if (eps) {
        if (eps->data_if >= 0) usb_host_interface_release(s_client, dev, (uint8_t)eps->data_if);
        if (eps->ctrl_if >= 0 && eps->ctrl_if != eps->data_if) {
            usb_host_interface_release(s_client, dev, (uint8_t)eps->ctrl_if);
        }
    }
    usb_host_device_close(s_client, dev);
}

/* Bulk IN read with clean cancel on timeout */
static int usb_bulk_in_read(usb_device_handle_t dev, usb_transfer_t *xfer, xfer_sync_t *sync,
                            uint8_t ep_in, size_t xfer_bytes, uint8_t *dst, size_t dst_cap,
                            uint32_t timeout_ms)
{
    xSemaphoreTake(sync->done, 0);
    sync->finished = false;
    xfer->device_handle = dev;
    xfer->bEndpointAddress = ep_in;
    xfer->num_bytes = xfer_bytes;
    xfer->callback = on_xfer_done;
    xfer->context = sync;
    xfer->timeout_ms = 0;

    if (usb_host_transfer_submit(xfer) != ESP_OK) return -1;

    int64_t end_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while (!sync->finished) {
        xSemaphoreTake(sync->done, pdMS_TO_TICKS(30));
        if (sync->finished) break;
        if (s_dev_gone || esp_timer_get_time() >= end_us) {
            usb_host_endpoint_halt(dev, ep_in);
            usb_host_endpoint_flush(dev, ep_in);
            for (int w = 0; w < 10 && !sync->finished; w++) {
                xSemaphoreTake(sync->done, pdMS_TO_TICKS(20));
            }
            usb_host_endpoint_clear(dev, ep_in);
            return s_dev_gone ? -2 : 0;
        }
    }

    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        int n = xfer->actual_num_bytes;
        if (n > (int)dst_cap) n = (int)dst_cap;
        if (n > 0) memcpy(dst, xfer->data_buffer, (size_t)n);
        return n;
    }
    if (xfer->status == USB_TRANSFER_STATUS_NO_DEVICE) return -2;
    usb_host_endpoint_halt(dev, ep_in);
    usb_host_endpoint_flush(dev, ep_in);
    usb_host_endpoint_clear(dev, ep_in);
    return -1;
}

static void poll_uart_if_enabled(void)
{
    if (!s_uart_installed) return;
    uint8_t buf[128];
    int n = uart_read_bytes(RADAR_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(20));
    if (n > 0) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        uint32_t prev_logs = s_state.sample.log_lines;
        for (int i = 0; i < n; i++) {
            mr60_event_t ev = mr60_parser_feed_byte(&s_parser, &s_state.sample, buf[i]);
            if (ev != MR60_EVT_NONE) on_parsed_event_locked(ev, MAIX_RADAR_SRC_UART);
        }
        if (s_state.sample.log_lines > prev_logs) {
            s_last_rx_us = esp_timer_get_time();
            s_state.connected = true;
            s_state.streaming = true;
        }
        xSemaphoreGive(s_lock);
    }
}

/* ── Wi-Fi ESPHome Native API (:6053) Client Session ───────────────────── */

static int tcp_send_all(int fd, const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    while (sent < len) {
        ssize_t w = send(fd, buf + sent, len - sent, 0);
        if (w <= 0) return -1;
        sent += (size_t)w;
    }
    return 0;
}

static void run_wifi_esphome_session(void)
{
    char host[48];
    uint16_t port;
    bool join_ap;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.source = MAIX_RADAR_SRC_WIFI;
    s_state.connected = false;
    join_ap = s_wifi_join_ap;
    port = s_state.wifi_port ? s_state.wifi_port : MR60_ESPHOME_API_PORT;
    if (join_ap) {
        snprintf(host, sizeof(host), "%s", MR60_ESPHOME_DEFAULT_AP_IP);
    } else {
        snprintf(host, sizeof(host), "%s",
                 s_state.wifi_host[0] ? s_state.wifi_host : MR60_ESPHOME_DEFAULT_AP_IP);
    }
    xSemaphoreGive(s_lock);

    maix_wifi_status_t wst;
    maix_wifi_get_status(&wst);

    if (join_ap) {
        if (!wst.sta_connected || strcmp(wst.ssid, MR60_ESPHOME_DEFAULT_AP) != 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            snprintf(s_state.status, sizeof(s_state.status), "Joining %s...", MR60_ESPHOME_DEFAULT_AP);
            xSemaphoreGive(s_lock);
            maix_wifi_connect(MR60_ESPHOME_DEFAULT_AP, "", false);
            for (int w = 0; w < 50 && s_wifi_enabled && !s_reconnect_req; w++) {
                vTaskDelay(pdMS_TO_TICKS(200));
                maix_wifi_get_status(&wst);
                if (wst.sta_connected && strcmp(wst.ssid, MR60_ESPHOME_DEFAULT_AP) == 0) break;
            }
        }
    }

    maix_wifi_get_status(&wst);
    if (!wst.sta_connected) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_state.status, sizeof(s_state.status),
                 join_ap ? "AP seeedstudio-mr60fda2 offline" : "Wi-Fi STA not connected");
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
    }

    char port_str[8];
    snprintf(port_str, sizeof(port_str), "%u", (unsigned)port);
    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
    struct addrinfo *res = NULL;
    if (getaddrinfo(host, port_str, &hints, &res) != 0 || !res) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_state.status, sizeof(s_state.status), "Resolve %s failed", host);
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
    }

    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        freeaddrinfo(res);
        vTaskDelay(pdMS_TO_TICKS(800));
        return;
    }

    /* Non-blocking connect with 4s timeout */
    int fl = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int cr = connect(fd, res->ai_addr, res->ai_addrlen);
    char resolved_ip[20] = {0};
    if (res->ai_family == AF_INET) {
        struct sockaddr_in *sin = (struct sockaddr_in *)res->ai_addr;
        inet_ntoa_r(sin->sin_addr, resolved_ip, sizeof(resolved_ip));
    }
    freeaddrinfo(res);

    if (cr < 0 && errno != EINPROGRESS) {
        close(fd);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_state.status, sizeof(s_state.status), "Connect %s:%u failed", host, port);
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(1000));
        return;
    }
    if (cr < 0) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        struct timeval tv = { .tv_sec = 4, .tv_usec = 0 };
        int sr = select(fd + 1, NULL, &wfds, NULL, &tv);
        int so_err = -1;
        socklen_t slen = sizeof(so_err);
        if (sr <= 0 || getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &slen) < 0 || so_err != 0) {
            close(fd);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            snprintf(s_state.status, sizeof(s_state.status), "No API at %s:%u", host, port);
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(1000));
            return;
        }
    }

    fcntl(fd, F_SETFL, fl & ~O_NONBLOCK);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    struct timeval rtv = { .tv_sec = 0, .tv_usec = 150000 };
    struct timeval stv = { .tv_sec = 2, .tv_usec = 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));

    mr60_esphome_api_t api;
    mr60_api_init(&api);
    s_reconnect_req = false;

    uint8_t tx[128];
    size_t n = mr60_api_build_hello(tx, sizeof(tx), "P4-EYE-MaixOS");
    if (n > 0 && tcp_send_all(fd, tx, n) != 0) {
        close(fd);
        return;
    }

    bool sent_connect = false;
    bool sent_query = false;
    bool sent_sub = false;
    bool sent_params = false;
    int64_t last_ping_us = esp_timer_get_time();

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.connected = true;
    s_state.source = MAIX_RADAR_SRC_WIFI;
    if (resolved_ip[0]) snprintf(s_state.sample.node_ip, sizeof(s_state.sample.node_ip), "%s", resolved_ip);
    snprintf(s_state.status, sizeof(s_state.status), "WiFi API %s:%u", host, port);
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "Connected MR60FDA2 ESPHome Native API at %s:%u", host, port);

    uint8_t rx[256];
    while (s_wifi_enabled && !s_uart_installed && !s_reconnect_req) {
        ssize_t r = recv(fd, rx, sizeof(rx), 0);
        if (r > 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            for (ssize_t i = 0; i < r; i++) {
                mr60_event_t ev = mr60_api_feed_byte(&api, &s_parser, &s_state.sample, rx[i]);
                if (ev != MR60_EVT_NONE) on_parsed_event_locked(ev, MAIX_RADAR_SRC_WIFI);
            }
            xSemaphoreGive(s_lock);

            if (api.bad_indicator || api.disconnect_req) break;

            if (api.ping_reply_pending) {
                api.ping_reply_pending = false;
                n = mr60_api_build_ping_resp(tx, sizeof(tx));
                if (n > 0 && tcp_send_all(fd, tx, n) != 0) break;
            }
            if (api.hello_ok && !sent_connect) {
                sent_connect = true;
                n = mr60_api_build_connect(tx, sizeof(tx), "");
                if (n > 0 && tcp_send_all(fd, tx, n) != 0) break;
            }
            if (api.auth_ok && !sent_query) {
                sent_query = true;
                n = mr60_api_build_query_entities(tx, sizeof(tx));
                if (n > 0 && tcp_send_all(fd, tx, n) != 0) break;
            }
            if (api.entities_done && !sent_sub) {
                sent_sub = true;
                api.subscribed = true;
                n = mr60_api_build_subscribe(tx, sizeof(tx), true);
                if (n > 0 && tcp_send_all(fd, tx, n) != 0) break;
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_state.streaming = true;
                xSemaphoreGive(s_lock);
            }
            if (api.subscribed && api.key_btn_get_params && !sent_params) {
                sent_params = true;
                n = mr60_api_build_button_cmd(tx, sizeof(tx), api.key_btn_get_params);
                if (n > 0) tcp_send_all(fd, tx, n);
            }
        } else if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            int64_t now = esp_timer_get_time();
            if (now - last_ping_us > 10000000LL) {
                last_ping_us = now;
                n = mr60_api_build_ping_req(tx, sizeof(tx));
                if (n > 0 && tcp_send_all(fd, tx, n) != 0) break;
            }
        } else {
            break;
        }
    }

    close(fd);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.connected = false;
    s_state.streaming = false;
    s_state.fps_hz = 0.0f;
    snprintf(s_state.status, sizeof(s_state.status),
             s_wifi_enabled ? "WiFi API disconnected" : "WiFi Radar OFF");
    xSemaphoreGive(s_lock);
    vTaskDelay(pdMS_TO_TICKS(300));
}

static void radar_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (s_uart_installed) {
            if (s_host_installed) stop_usb_host_stack();
            poll_uart_if_enabled();
            continue;
        }
        if (s_wifi_enabled) {
            if (s_host_installed) stop_usb_host_stack();
            run_wifi_esphome_session();
            continue;
        }

        bool want_usb = (s_app_active || s_usb_pinned);
        if (!want_usb) {
            if (s_host_installed) {
                stop_usb_host_stack();
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!s_host_installed) {
            if (start_usb_host_stack() != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;
            }
        }

        uint8_t addrs[8] = {0};
        int num_addrs = 0;
        if (usb_host_device_addr_list_fill(sizeof(addrs), addrs, &num_addrs) != ESP_OK || num_addrs <= 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_state.connected = false;
            s_state.streaming = false;
            snprintf(s_state.status, sizeof(s_state.status), "Plug MR60FDA2 into P4-EYE USB 2.0");
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        usb_device_handle_t found_dev = NULL;
        mr60_usb_eps_t found_eps;
        uint16_t found_vid = 0, found_pid = 0;
        char found_ser[48] = {0};

        for (int pass = 0; pass < 2 && !found_dev; pass++) {
            for (int i = 0; i < num_addrs; i++) {
                usb_device_handle_t dh = NULL;
                if (usb_host_device_open(s_client, addrs[i], &dh) != ESP_OK) continue;

                const usb_device_desc_t *dd = NULL;
                const usb_config_desc_t *cd = NULL;
                if (usb_host_get_device_descriptor(dh, &dd) != ESP_OK || !dd ||
                    usb_host_get_active_config_descriptor(dh, &cd) != ESP_OK || !cd) {
                    usb_host_device_close(s_client, dh);
                    continue;
                }

                bool is_c6 = (dd->idVendor == 0x303A && dd->idProduct == 0x1001);
                if ((pass == 0) != is_c6) {
                    usb_host_device_close(s_client, dh);
                    continue;
                }

                mr60_usb_eps_t eps;
                if (!mr60_usb_parse_config((const uint8_t *)cd, cd->wTotalLength,
                                           dd->idVendor, dd->idProduct, dd->bDeviceClass, &eps)) {
                    usb_host_device_close(s_client, dh);
                    continue;
                }

                if (!configure_usb_serial_dev(dh, &eps, 115200)) {
                    usb_host_device_close(s_client, dh);
                    continue;
                }

                usb_device_info_t dinfo = {0};
                if (usb_host_device_info(dh, &dinfo) == ESP_OK) {
                    ascii_from_usb_str(found_ser, sizeof(found_ser), dinfo.str_desc_serial_num);
                }
                found_dev = dh;
                found_eps = eps;
                found_vid = dd->idVendor;
                found_pid = dd->idProduct;
                break;
            }
        }

        if (!found_dev) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            snprintf(s_state.status, sizeof(s_state.status), "USB dev (%d) - waiting for MR60FDA2", num_addrs);
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(350));
            continue;
        }

        s_open_dev = found_dev;
        s_dev_gone = false;
        s_reconnect_req = false;

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state.connected = true;
        s_state.source = MAIX_RADAR_SRC_USB;
        s_state.usb_vid = found_vid;
        s_state.usb_pid = found_pid;
        snprintf(s_state.usb_serial, sizeof(s_state.usb_serial), "%s", found_ser);
        snprintf(s_state.status, sizeof(s_state.status), "USB %04x:%04x %.18s",
                 found_vid, found_pid, found_ser[0] ? found_ser : "MR60FDA2");
        xSemaphoreGive(s_lock);

        ESP_LOGI(TAG, "Claimed MR60FDA2 USB %04x:%04x (%s) IF=%d EP_IN=0x%02x",
                 found_vid, found_pid, found_ser, found_eps.data_if, found_eps.ep_in);

        size_t mps = found_eps.ep_in_mps ? found_eps.ep_in_mps : 64;
        size_t xfer_sz = usb_round_up_to_mps(256, mps);
        usb_transfer_t *rx_xfer = NULL;
        xfer_sync_t rx_sync = { .done = xSemaphoreCreateBinary(), .finished = false };

        if (rx_sync.done && usb_host_transfer_alloc(xfer_sz, 0, &rx_xfer) == ESP_OK) {
            uint8_t rxbuf[256];
            int errs = 0;
            while ((s_app_active || s_usb_pinned) && !s_uart_installed && !s_wifi_enabled &&
                   !s_dev_gone && !s_reconnect_req) {
                int r = usb_bulk_in_read(found_dev, rx_xfer, &rx_sync, found_eps.ep_in,
                                         xfer_sz, rxbuf, sizeof(rxbuf), 120);
                if (r > 0) {
                    errs = 0;
                    int off = (found_eps.kind == MR60_USB_FTDI && r >= 2) ? 2 : 0;
                    xSemaphoreTake(s_lock, portMAX_DELAY);
                    uint32_t prev_logs = s_state.sample.log_lines;
                    for (int i = off; i < r; i++) {
                        mr60_event_t ev = mr60_parser_feed_byte(&s_parser, &s_state.sample, rxbuf[i]);
                        if (ev != MR60_EVT_NONE) on_parsed_event_locked(ev, MAIX_RADAR_SRC_USB);
                    }
                    if (s_state.sample.log_lines > prev_logs) {
                        s_last_rx_us = esp_timer_get_time();
                        s_state.streaming = true;
                    }
                    xSemaphoreGive(s_lock);
                } else if (r == 0) {
                    xSemaphoreTake(s_lock, portMAX_DELAY);
                    int64_t idle_lim = (s_state.sample.proto == MR60_PROTO_CUSTOM_RAD) ? 1800000LL : 5000000LL;
                    if (s_last_rx_us > 0 && (esp_timer_get_time() - s_last_rx_us) > idle_lim) {
                        s_state.streaming = false;
                        s_state.fps_hz = 0.0f;
                    }
                    xSemaphoreGive(s_lock);
                } else if (r == -2 || ++errs > 8) {
                    break;
                }
            }
        }

        if (rx_xfer) usb_host_transfer_free(rx_xfer);
        if (rx_sync.done) vSemaphoreDelete(rx_sync.done);

        s_open_dev = NULL;
        release_and_close_usb_dev(found_dev, &found_eps);

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state.connected = false;
        s_state.streaming = false;
        s_state.fps_hz = 0.0f;
        snprintf(s_state.status, sizeof(s_state.status), "Radar disconnected");
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

/* ── Public Control API ────────────────────────────────────────────────── */

esp_err_t maix_radar_init(void)
{
    if (s_lock) return ESP_OK;
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;

    memset(&s_state, 0, sizeof(s_state));
    mr60_parser_init(&s_parser, &s_state.sample);
    s_state.range_scale_cm = k_scales_cm[s_scale_idx];
    snprintf(s_state.wifi_host, sizeof(s_state.wifi_host), "%s", MR60_ESPHOME_DEFAULT_AP_IP);
    s_state.wifi_port = MR60_ESPHOME_API_PORT;
    snprintf(s_state.status, sizeof(s_state.status), "Open 60GHz Radar (USB-OTG / WiFi API)");

    BaseType_t ok = xTaskCreatePinnedToCore(radar_worker_task, "maix_radar", 10240, NULL, 5, NULL, 0);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

void maix_radar_set_app_active(bool active)
{
    s_app_active = active;
}

void maix_radar_set_usb_pinned(bool enable)
{
    if (enable) s_wifi_enabled = false;
    s_usb_pinned = enable;
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state.usb_host_pinned = enable;
        if (enable) s_state.wifi_enabled = false;
        xSemaphoreGive(s_lock);
    }
}

bool maix_radar_is_usb_pinned(void) { return s_usb_pinned; }
bool maix_radar_is_usb_active(void) { return s_host_installed; }

esp_err_t maix_radar_open_uart(int rx_pin, int tx_pin, int baud)
{
    if (baud <= 0) baud = 115200;
    if (s_uart_installed) {
        uart_driver_delete(RADAR_UART_NUM);
        s_uart_installed = false;
    }
    uart_config_t ucfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(RADAR_UART_NUM, 1024, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    err = uart_param_config(RADAR_UART_NUM, &ucfg);
    if (err != ESP_OK) { uart_driver_delete(RADAR_UART_NUM); return err; }
    err = uart_set_pin(RADAR_UART_NUM, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) { uart_driver_delete(RADAR_UART_NUM); return err; }

    /* Query parameters in case a raw Seeed MR60FDA2 module is wired directly to UART1 */
    if (tx_pin >= 0) {
        uint8_t qcmd[8];
        mr60_build_get_params_cmd(qcmd);
        uart_write_bytes(RADAR_UART_NUM, qcmd, sizeof(qcmd));
    }

    s_wifi_enabled = false;
    s_uart_installed = true;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.uart_enabled = true;
    s_state.wifi_enabled = false;
    s_state.source = MAIX_RADAR_SRC_UART;
    snprintf(s_state.status, sizeof(s_state.status), "UART1 RX=%d TX=%d @ %d", rx_pin, tx_pin, baud);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

void maix_radar_close_uart(void)
{
    if (!s_uart_installed) return;
    s_uart_installed = false;
    uart_driver_delete(RADAR_UART_NUM);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.uart_enabled = false;
    if (!s_host_installed && !s_wifi_enabled) {
        s_state.connected = false;
        s_state.streaming = false;
        s_state.source = MAIX_RADAR_SRC_NONE;
    }
    xSemaphoreGive(s_lock);
}

esp_err_t maix_radar_open_wifi(const char *host, uint16_t port, bool join_radar_ap)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    if (s_uart_installed) maix_radar_close_uart();
    s_usb_pinned = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.usb_host_pinned = false;
    if (host && host[0]) {
        snprintf(s_state.wifi_host, sizeof(s_state.wifi_host), "%s", host);
    } else if (join_radar_ap || !s_state.wifi_host[0]) {
        snprintf(s_state.wifi_host, sizeof(s_state.wifi_host), "%s", MR60_ESPHOME_DEFAULT_AP_IP);
    }
    s_state.wifi_port = port ? port : MR60_ESPHOME_API_PORT;
    s_state.wifi_join_ap = join_radar_ap;
    s_state.wifi_enabled = true;
    s_state.source = MAIX_RADAR_SRC_WIFI;
    snprintf(s_state.status, sizeof(s_state.status), "WiFi API -> %s:%u",
             join_radar_ap ? MR60_ESPHOME_DEFAULT_AP_IP : s_state.wifi_host,
             (unsigned)s_state.wifi_port);
    xSemaphoreGive(s_lock);

    s_wifi_join_ap = join_radar_ap;
    s_wifi_enabled = true;
    s_reconnect_req = true;
    return ESP_OK;
}

void maix_radar_close_wifi(void)
{
    s_wifi_enabled = false;
    s_reconnect_req = true;
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.wifi_enabled = false;
    if (!s_host_installed && !s_uart_installed) {
        s_state.connected = false;
        s_state.streaming = false;
        s_state.source = MAIX_RADAR_SRC_NONE;
    }
    xSemaphoreGive(s_lock);
}

bool maix_radar_is_wifi_enabled(void) { return s_wifi_enabled; }

void maix_radar_request_reconnect(void) { s_reconnect_req = true; }

void maix_radar_clear_fall(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.fall_latched = false;
    xSemaphoreGive(s_lock);
}

int maix_radar_step_scale(int delta)
{
    s_scale_idx = (s_scale_idx + (delta >= 0 ? 1 : 2)) % 3;
    int cm = (int)k_scales_cm[s_scale_idx];
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state.range_scale_cm = cm;
        xSemaphoreGive(s_lock);
    }
    return cm;
}

int maix_radar_get_scale_cm(void) { return (int)k_scales_cm[s_scale_idx]; }

void maix_radar_get_state(maix_radar_state_t *out)
{
    if (!out) return;
    if (!s_lock) {
        memset(out, 0, sizeof(*out));
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_state;
    xSemaphoreGive(s_lock);
}

/* ── 240x240-Centered RGB565 Visualization (x = 40..279 inside 320x240) ── */

static void draw_semi_arc_fb(uint16_t *fb, int cx, int cy, int r, uint16_t col)
{
    int px = cx - r, py = cy;
    for (int i = 1; i <= 24; i++) {
        float a = 3.14159265f * (1.0f - (float)i / 24.0f);
        int nx = cx + (int)lroundf(cosf(a) * (float)r);
        int ny = cy - (int)lroundf(sinf(a) * (float)r);
        maix_draw_line(fb, 320, 240, px, py, nx, ny, col, 1);
        px = nx;
        py = ny;
    }
}

static void dim_rect_50(uint16_t *fb, int x, int y, int rw, int rh)
{
    if (x < 0) { rw += x; x = 0; }
    if (y < 0) { rh += y; y = 0; }
    if (x + rw > 320) rw = 320 - x;
    if (y + rh > 240) rh = 240 - y;
    for (int j = y; j < y + rh; j++) {
        uint16_t *row = &fb[j * 320 + x];
        for (int i = 0; i < rw; i++) {
            row[i] = (uint16_t)((row[i] >> 1) & 0x7BEFu);
        }
    }
}

void maix_radar_render_frame(uint16_t *fb, maix_radar_view_t view)
{
    if (!fb) return;
    maix_radar_state_t st;
    maix_radar_get_state(&st);

    const int x0 = 40; /* 240x240 LCD visible window: x = 40..279, y = 0..215 (HUD bar y = 216..239) */
    const int max_cm = st.range_scale_cm > 0 ? st.range_scale_cm : 300;
    const int64_t now_us = esp_timer_get_time();
    const bool pulse = ((now_us / 220000LL) & 1) != 0;
    const bool fall_alert = st.sample.fall || st.fall_latched;
    const bool has_rv = st.sample.has_range_vel;

    const uint16_t c_navy   = MAIX_RGB565(8, 16, 34);
    const uint16_t c_panel  = MAIX_RGB565(14, 28, 54);
    const uint16_t c_grid   = MAIX_RGB565(22, 85, 72);
    const uint16_t c_dim    = MAIX_RGB565(145, 168, 196);

    if (view == MAIX_RADAR_VIEW_FUSION) {
        /* Mode 0: Live Camera + Translucent 60GHz Radar HUD Fusion */
        dim_rect_50(fb, x0 + 4, 4, 232, 38);
        maix_draw_rect(fb, 320, 240, x0 + 4, 4, 232, 38,
                       fall_alert ? MAIX_COL_RED : (st.sample.presence ? MAIX_COL_GREEN : MAIX_COL_CYAN), 1);

        char l1[40], l2[40];
        if (st.streaming) {
            if (has_rv) {
                snprintf(l1, sizeof(l1), "%s %.2fm %+ldcm/s",
                         st.sample.presence ? "HUMAN" : "CLEAR",
                         st.sample.dist_cm / 100.0f, (long)st.sample.vel_cms);
                snprintf(l2, sizeof(l2), "E:%ld  Lux:%ld  %.0fHz (0-%.1fm)",
                         (long)st.sample.energy, (long)st.sample.lux, st.fps_hz, max_cm / 100.0f);
            } else {
                snprintf(l1, sizeof(l1), "%s  [%s]",
                         fall_alert ? "FALL!!" : (st.sample.presence ? "HUMAN PRESENT" : "AREA CLEAR"),
                         st.source == MAIX_RADAR_SRC_WIFI ? "WiFi API" : "ESPHome");
                snprintf(l2, sizeof(l2), "Lux:%.1flx  H:%.1fm  S:%u",
                         (double)st.sample.lux_f,
                         (st.sample.install_height_cm > 0 ? st.sample.install_height_cm : 260) / 100.0f,
                         (unsigned)st.sample.sensitivity);
            }
        } else {
            const char *src_tag = st.wifi_enabled ? "WIFI-API"
                                : (st.usb_host_enabled ? "USB-HOST"
                                : (st.uart_enabled ? "UART1" : "OFF"));
            snprintf(l1, sizeof(l1), "60GHz MR60FDA2 (%s)", src_tag);
            snprintf(l2, sizeof(l2), "%.30s", st.status);
        }
        maix_draw_string(fb, 320, 240, x0 + 10, 9, l1,
                         fall_alert ? MAIX_COL_RED : (st.sample.presence ? MAIX_COL_GREEN : MAIX_COL_YELLOW), 1);
        maix_draw_string(fb, 320, 240, x0 + 10, 25, l2, MAIX_COL_WHITE, 1);

        /* Corner mini polar radar scope (bottom-right of 240x240 LCD, above bottom HUD bar) */
        int rcx = x0 + 186, rcy = 204, rmax = 46;
        dim_rect_50(fb, rcx - 50, rcy - 52, 100, 58);
        draw_semi_arc_fb(fb, rcx, rcy, rmax / 2, c_grid);
        draw_semi_arc_fb(fb, rcx, rcy, rmax, MAIX_COL_GREEN);
        maix_draw_line(fb, 320, 240, rcx - rmax, rcy, rcx + rmax, rcy, c_grid, 1);
        maix_draw_line(fb, 320, 240, rcx, rcy, rcx, rcy - rmax, c_grid, 1);

        if (st.streaming && (st.sample.presence || fall_alert || (has_rv && st.sample.dist_cm > 0))) {
            int eff_cm = has_rv ? st.sample.dist_cm
                       : (st.sample.install_height_cm > 0 ? st.sample.install_height_cm * 6 / 10 : max_cm / 2);
            float norm = (float)eff_cm / (float)max_cm;
            if (norm < 0.2f && !has_rv) norm = 0.45f;
            if (norm > 1.0f) norm = 1.0f;
            int lat = has_rv ? (int)(MR60_Clamp(st.sample.vel_cms, -100, 100) * 18 / 100) : 0;
            int bx = rcx + lat;
            int by = rcy - (int)(norm * (float)rmax);
            uint16_t bcol = fall_alert ? MAIX_COL_RED : MAIX_COL_GREEN;
            maix_draw_circle(fb, 320, 240, bx, by, pulse ? 5 : 3, bcol, -1);

            int reticle_r = 38 - (int)(norm * 24.0f);
            maix_draw_circle(fb, 320, 240, 160, 120, reticle_r, bcol, 2);
            maix_draw_cross(fb, 320, 240, 160, 120, bcol, 8);
        }

        if (fall_alert && pulse) {
            maix_draw_filled_rect(fb, 320, 240, x0 + 14, 92, 212, 34, MAIX_COL_RED);
            maix_draw_rect(fb, 320, 240, x0 + 14, 92, 212, 34, MAIX_COL_WHITE, 2);
            maix_draw_string(fb, 320, 240, x0 + 30, 102, "FALL DETECTED!", MAIX_COL_WHITE, 2);
        }
        return;
    }

    /* Full dark-navy background for Scope & Charts modes */
    maix_draw_filled_rect(fb, 320, 240, 0, 0, 320, 240, c_navy);

    if (view == MAIX_RADAR_VIEW_SCOPE) {
        /* Mode 1: Dedicated 180-deg Polar Radar Scope + Telemetry */
        maix_draw_filled_rect(fb, 320, 240, x0 + 4, 4, 232, 22, c_panel);
        char hdr[38];
        snprintf(hdr, sizeof(hdr), "%s %s v%s 0-%.1fm",
                 st.sample.model[0] ? st.sample.model : "MR60FDA2",
                 mr60_proto_name(st.sample.proto),
                 st.sample.fw_ver[0] ? st.sample.fw_ver : "2.1",
                 max_cm / 100.0f);
        maix_draw_string(fb, 320, 240, x0 + 8, 10, hdr, MAIX_COL_CYAN, 1);

        int cx = 160, cy = 152, rmax = 104;
        for (int deg = -90; deg <= 90; deg += 30) {
            float rad = (90.0f - (float)deg) * 3.14159265f / 180.0f;
            maix_draw_line(fb, 320, 240, cx, cy,
                           cx + (int)lroundf(cosf(rad) * (float)rmax),
                           cy - (int)lroundf(sinf(rad) * (float)rmax), c_grid, 1);
        }
        for (int k = 1; k <= 3; k++) {
            int rr = rmax * k / 3;
            draw_semi_arc_fb(fb, cx, cy, rr, k == 3 ? MAIX_COL_GREEN : c_grid);
        }

        if (st.connected) {
            float t = (float)(now_us % 2200000LL) / 2200000.0f;
            float tri = t < 0.5f ? (t * 2.0f) : (2.0f - t * 2.0f);
            float deg = -75.0f + tri * 150.0f;
            float rad = (90.0f - deg) * 3.14159265f / 180.0f;
            maix_draw_line(fb, 320, 240, cx, cy,
                           cx + (int)lroundf(cosf(rad) * (float)rmax),
                           cy - (int)lroundf(sinf(rad) * (float)rmax),
                           fall_alert ? MAIX_COL_RED : MAIX_COL_GREEN, 1);
        }

        if (has_rv) {
            int tn = st.h_count < 16 ? st.h_count : 16;
            for (int i = tn - 1; i >= 1; i--) {
                int idx = (st.h_head - 1 - i + MAIX_RADAR_HIST_LEN * 2) % MAIX_RADAR_HIST_LEN;
                if (!(st.h_flags[idx] & 1)) continue;
                float norm = (float)st.h_dist[idx] / (float)max_cm;
                if (norm > 1.0f) norm = 1.0f;
                int bx = cx + (int)(MR60_Clamp(st.h_vel[idx], -100, 100) * 26 / 100);
                int by = cy - (int)(norm * (float)rmax);
                maix_draw_circle(fb, 320, 240, bx, by, 2, c_grid, -1);
            }
            if (st.streaming && (st.sample.presence || st.sample.dist_cm > 0)) {
                float norm = (float)st.sample.dist_cm / (float)max_cm;
                if (norm > 1.0f) norm = 1.0f;
                int bx = cx + (int)(MR60_Clamp(st.sample.vel_cms, -100, 100) * 26 / 100);
                int by = cy - (int)(norm * (float)rmax);
                uint16_t bcol = fall_alert ? MAIX_COL_RED : (st.sample.vel_cms < -12 ? MAIX_COL_ORANGE : MAIX_COL_GREEN);
                maix_draw_circle(fb, 320, 240, bx, by, pulse ? 8 : 6, bcol, 1);
                maix_draw_circle(fb, 320, 240, bx, by, 3, MAIX_COL_WHITE, -1);
            }
        } else if (st.streaming && (st.sample.presence || fall_alert)) {
            int eff_cm = st.sample.install_height_cm > 0 ? (st.sample.install_height_cm * 6 / 10) : (max_cm / 2);
            float norm = (float)eff_cm / (float)max_cm;
            if (norm < 0.25f) norm = 0.25f;
            if (norm > 0.85f) norm = 0.85f;
            int rr = (int)(norm * (float)rmax);
            uint16_t bcol = fall_alert ? MAIX_COL_RED : MAIX_COL_GREEN;
            draw_semi_arc_fb(fb, cx, cy, rr, bcol);
            maix_draw_circle(fb, 320, 240, cx, cy - rr, pulse ? 10 : 7, bcol, 1);
            maix_draw_circle(fb, 320, 240, cx, cy - rr, 3, MAIX_COL_WHITE, -1);
        }

        maix_draw_circle(fb, 320, 240, cx, cy, 3, st.connected ? MAIX_COL_GREEN : c_dim, -1);

        /* Bottom telemetry panel (y = 158..212) */
        maix_draw_filled_rect(fb, 320, 240, x0 + 4, 158, 232, 54, c_panel);
        char r1[38], r2[38], r3[38];
        snprintf(r1, sizeof(r1), "Pres:%s  Fall:%s",
                 st.sample.presence ? "HUMAN" : "CLEAR",
                 fall_alert ? "ALARM!" : "OK");
        if (has_rv) {
            snprintf(r2, sizeof(r2), "Dist:%ldcm (%.2fm)  Vel:%+ldcm/s",
                     (long)st.sample.dist_cm, st.sample.dist_cm / 100.0f, (long)st.sample.vel_cms);
            if (st.streaming) {
                snprintf(r3, sizeof(r3), "Energy:%ld  Lux:%ldlx  Pkts:%lu",
                         (long)st.sample.energy, (long)st.sample.lux, (unsigned long)st.sample.rad_frames);
            } else {
                snprintf(r3, sizeof(r3), "%.34s", st.status);
            }
        } else {
            snprintf(r2, sizeof(r2), "Lux:%.1flx (BH1750)  Upd:%lu",
                     (double)st.sample.lux_f, (unsigned long)st.sample.rad_frames);
            if (st.streaming) {
                snprintf(r3, sizeof(r3), "Mount:%.2fm  Thr:%.2fm  Sens:%u",
                         (st.sample.install_height_cm > 0 ? st.sample.install_height_cm : 260) / 100.0f,
                         (st.sample.height_threshold_cm >= 0 ? st.sample.height_threshold_cm : 60) / 100.0f,
                         (unsigned)st.sample.sensitivity);
            } else {
                snprintf(r3, sizeof(r3), "%.34s", st.status);
            }
        }
        maix_draw_string(fb, 320, 240, x0 + 10, 163, r1,
                         fall_alert ? MAIX_COL_RED : (st.sample.presence ? MAIX_COL_GREEN : c_dim), 1);
        maix_draw_string(fb, 320, 240, x0 + 10, 179, r2, MAIX_COL_WHITE, 1);
        maix_draw_string(fb, 320, 240, x0 + 10, 195, r3, st.streaming ? MAIX_COL_YELLOW : MAIX_COL_ORANGE, 1);
        return;
    }

    /* Mode 2: 3 Stacked Strip Charts */
    int16_t pres_ring[MAIX_RADAR_HIST_LEN];
    for (int i = 0; i < MAIX_RADAR_HIST_LEN; i++) {
        pres_ring[i] = (st.h_flags[i] & 2) ? 2 : ((st.h_flags[i] & 1) ? 1 : 0);
    }
    int32_t lux_hi = st.peak_lux > 40 ? (st.peak_lux * 12 / 10 + 10) : 50;

    struct {
        const char *name;
        const int16_t *ring;
        int32_t lo, hi, cur;
        uint16_t col;
    } charts[3] = {
        {
            has_rv ? "DIST cm" : "PRES / FALL",
            has_rv ? st.h_dist : pres_ring,
            0,
            has_rv ? max_cm : 2,
            has_rv ? st.sample.dist_cm : (fall_alert ? 2 : (st.sample.presence ? 1 : 0)),
            MAIX_COL_GREEN
        },
        {
            has_rv ? "VEL cm/s" : "LIGHT lx",
            has_rv ? st.h_vel : st.h_lux,
            has_rv ? -120 : 0,
            has_rv ? 120 : lux_hi,
            has_rv ? st.sample.vel_cms : st.sample.lux,
            MAIX_COL_CYAN
        },
        {
            has_rv ? "ENERGY" : "MOUNT cm",
            has_rv ? st.h_energy : st.h_mount,
            has_rv ? 0 : 200,
            has_rv ? 300 : 320,
            has_rv ? st.sample.energy : (st.sample.install_height_cm > 0 ? st.sample.install_height_cm : 260),
            MAIX_COL_ORANGE
        },
    };

    for (int c = 0; c < 3; c++) {
        int cy0 = 4 + c * 70;
        maix_draw_filled_rect(fb, 320, 240, x0 + 4, cy0, 232, 66, c_panel);
        char lbl[36];
        snprintf(lbl, sizeof(lbl), "%s: %ld", charts[c].name, (long)charts[c].cur);
        maix_draw_string(fb, 320, 240, x0 + 8, cy0 + 4, lbl, charts[c].col, 1);

        int gx = x0 + 8, gy = cy0 + 16, gw = 224, gh = 46;
        maix_draw_filled_rect(fb, 320, 240, gx, gy, gw, gh, c_navy);
        if (charts[c].lo < 0 && charts[c].hi > 0) {
            int zy = gy + gh / 2;
            maix_draw_line(fb, 320, 240, gx, zy, gx + gw - 1, zy, c_grid, 1);
        }

        if (st.h_count >= 2) {
            int start = (st.h_head - st.h_count + MAIX_RADAR_HIST_LEN * 2) % MAIX_RADAR_HIST_LEN;
            int px = 0, py = 0;
            for (int i = 0; i < st.h_count; i++) {
                int idx = (start + i) % MAIX_RADAR_HIST_LEN;
                int32_t v = MR60_Clamp(charts[c].ring[idx], charts[c].lo, charts[c].hi);
                int sx = gx + i * (gw - 1) / (MAIX_RADAR_HIST_LEN - 1);
                int sy = gy + gh - 2 - (int)((v - charts[c].lo) * (gh - 4) / (charts[c].hi - charts[c].lo));
                if (i > 0) {
                    uint16_t lc = (st.h_flags[idx] & 2) ? MAIX_COL_RED : charts[c].col;
                    maix_draw_line(fb, 320, 240, px, py, sx, sy, lc, 1);
                }
                px = sx;
                py = sy;
            }
        }
    }
}

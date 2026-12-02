#include "maix_comm.h"

#include <errno.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "maix_comm";

#define MAX_COMM_CLIENTS 4

static int s_clients[MAX_COMM_CLIENTS] = {-1, -1, -1, -1};
static SemaphoreHandle_t s_lock = NULL;
static bool s_started = false;

uint16_t maix_comm_crc16_ibm(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1) crc = (uint16_t)((crc >> 1) ^ 0xA001);
            else crc >>= 1;
        }
    }
    return crc;
}

size_t maix_comm_encode(uint8_t flags, uint8_t cmd, const uint8_t *body, size_t body_len,
                        uint8_t *out_buf, size_t out_cap)
{
    size_t payload_len = 2 + body_len; /* flags + cmd + body */
    size_t total = 4 + 4 + payload_len + 2;
    if (!out_buf || total > out_cap) return 0;

    out_buf[0] = 0xAA;
    out_buf[1] = 0xCA;
    out_buf[2] = 0xAC;
    out_buf[3] = 0xBB;

    uint32_t data_len_field = (uint32_t)(payload_len + 2);
    out_buf[4] = (uint8_t)(data_len_field & 0xFF);
    out_buf[5] = (uint8_t)((data_len_field >> 8) & 0xFF);
    out_buf[6] = (uint8_t)((data_len_field >> 16) & 0xFF);
    out_buf[7] = (uint8_t)((data_len_field >> 24) & 0xFF);

    out_buf[8] = flags;
    out_buf[9] = cmd;
    if (body && body_len > 0) {
        memcpy(out_buf + 10, body, body_len);
    }
    uint16_t crc = maix_comm_crc16_ibm(out_buf, 10 + body_len);
    out_buf[10 + body_len] = (uint8_t)(crc & 0xFF);
    out_buf[11 + body_len] = (uint8_t)((crc >> 8) & 0xFF);
    return total;
}

static void comm_server_task(void *arg)
{
    (void)arg;
    /* Wait briefly for netif */
    vTaskDelay(pdMS_TO_TICKS(1500));

    int srv = -1;
    while (srv < 0) {
        srv = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
        if (srv < 0) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        int opt = 1;
        setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
        struct sockaddr_in addr = {0};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(MAIX_COMM_TCP_PORT);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(srv, 4) != 0) {
            close(srv);
            srv = -1;
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_LOGI(TAG, "CommProtocol TCP server listening on port %d", MAIX_COMM_TCP_PORT);

    while (1) {
        struct sockaddr_in caddr;
        socklen_t clen = sizeof(caddr);
        int cfd = accept(srv, (struct sockaddr *)&caddr, &clen);
        if (cfd < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        struct timeval tv = {.tv_sec = 0, .tv_usec = 150000};
        setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        xSemaphoreTake(s_lock, portMAX_DELAY);
        int slot = -1;
        for (int i = 0; i < MAX_COMM_CLIENTS; i++) {
            if (s_clients[i] < 0) {
                s_clients[i] = cfd;
                slot = i;
                break;
            }
        }
        xSemaphoreGive(s_lock);
        if (slot < 0) {
            close(cfd);
        } else {
            ESP_LOGI(TAG, "CommProtocol client connected (slot %d)", slot);
        }
    }
}

void maix_comm_start(void)
{
    if (s_started) return;
    s_started = true;
    s_lock = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(comm_server_task, "maix_comm", 4096, NULL, 3, NULL, 1);
}

void maix_comm_report(uint8_t cmd, const uint8_t *body, size_t body_len)
{
    if (!s_lock) return;
    uint8_t frame[512];
    size_t flen = maix_comm_encode(0x80, cmd, body, body_len, frame, sizeof(frame));
    if (flen == 0) return;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MAX_COMM_CLIENTS; i++) {
        if (s_clients[i] >= 0) {
            ssize_t wr = send(s_clients[i], frame, flen, MSG_DONTWAIT);
            if (wr < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                close(s_clients[i]);
                s_clients[i] = -1;
            }
        }
    }
    xSemaphoreGive(s_lock);
}

void maix_comm_report_text(uint8_t cmd, const char *text)
{
    if (!text) return;
    size_t n = strlen(text);
    if (n > 480) n = 480;
    maix_comm_report(cmd, (const uint8_t *)text, n);
}

int maix_comm_client_count(void)
{
    if (!s_lock) return 0;
    int cnt = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MAX_COMM_CLIENTS; i++) {
        if (s_clients[i] >= 0) cnt++;
    }
    xSemaphoreGive(s_lock);
    return cnt;
}

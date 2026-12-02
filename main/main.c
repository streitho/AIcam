#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "maix_camera.h"
#include "maix_comm.h"
#include "maix_hw.h"
#include "maix_py.h"
#include "maix_ui.h"
#include "maix_web.h"
#include "maix_wifi.h"

static const char *TAG = "maixos";

void app_main(void)
{
    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "  ESP32-P4-EYE MaixOS ROM (MaixPy v4)");
    ESP_LOGI(TAG, "==========================================");

    lv_display_t *disp = NULL;
    ESP_ERROR_CHECK(maix_hw_init(&disp));
    ESP_ERROR_CHECK(maix_py_init());
    ESP_ERROR_CHECK(maix_cam_init());

    maix_ui_init(disp);
    maix_wifi_start_async();
    maix_comm_start();

    /* Give Wi-Fi netif a brief moment to initialize before starting HTTP servers */
    vTaskDelay(pdMS_TO_TICKS(1500));
    maix_web_start();

    ESP_LOGI(TAG, "MaixOS ready! Web IDE http://%s | MJPEG :81/stream | Comm :5555",
             maix_wifi_best_ip());
}

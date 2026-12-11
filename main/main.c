#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "maix_boot.h"
#include "maix_camera.h"
#include "maix_comm.h"
#include "maix_hw.h"
#include "maix_py.h"
#include "maix_radar.h"
#include "maix_sonic.h"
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

    /* Start background subsystems while the hardware-JPEG boot movie plays */
    ESP_ERROR_CHECK(maix_py_init());
    ESP_ERROR_CHECK(maix_cam_init());
    ESP_ERROR_CHECK(maix_radar_init());
    ESP_ERROR_CHECK(maix_sonic_init());
    maix_wifi_start_async();
    maix_comm_start();

    maix_boot_play(disp);

    maix_ui_init(disp);
    maix_web_start();

    ESP_LOGI(TAG, "MaixOS ready! Web IDE http://%s/ide | Live http://%s | MJPEG :81/stream | Comm :5555",
             maix_wifi_best_ip(), maix_wifi_best_ip());
}

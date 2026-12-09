#include "maix_hw.h"
#include "maix_usb.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "bsp/esp32_p4_eye.h"
#include "driver/ledc.h"
#include "esp_codec_dev.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_spiffs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "iot_button.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "maix_hw";

static bool s_sd_mounted = false;
static bool s_spiffs_mounted = false;
static bool s_led_on = false;
static int s_led_pct = 0;
static bool s_led_pwm_ready = false;
static int s_brightness = 90;
static esp_codec_dev_handle_t s_mic_dev = NULL;
static bool s_mic_opened = false;
static bool s_bat_inited = false;
static maix_back_btn_cb_t s_back_cb = NULL;
static maix_cfg_t s_cfg;

static void mkdir_p(const char *path)
{
    struct stat st;
    if (stat(path, &st) != 0) {
        mkdir(path, 0775);
    }
}

static void back_btn_single_cb(void *arg, void *usr_data)
{
    (void)arg;
    (void)usr_data;
    if (s_back_cb) s_back_cb(false);
}

static void back_btn_long_cb(void *arg, void *usr_data)
{
    (void)arg;
    (void)usr_data;
    if (s_back_cb) s_back_cb(true);
}

void maix_hw_register_back_btn_cb(maix_back_btn_cb_t cb)
{
    s_back_cb = cb;
}

void maix_cfg_load(maix_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    uint8_t mac[6] = {0};
    esp_efuse_mac_get_default(mac);
    snprintf(cfg->ap_ssid, sizeof(cfg->ap_ssid), "MaixP4-EYE-%02X%02X", mac[4], mac[5]);
    strncpy(cfg->ap_pass, "maixcam2", sizeof(cfg->ap_pass) - 1);
    cfg->brightness = 90;
    cfg->led_on = false;
    cfg->hflip = false;
    cfg->vflip = false;
    cfg->blob_preset = 0;

    nvs_handle_t h;
    if (nvs_open("maixos", NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(cfg->wifi_ssid);
        nvs_get_str(h, "sta_ssid", cfg->wifi_ssid, &len);
        len = sizeof(cfg->wifi_pass);
        nvs_get_str(h, "sta_pass", cfg->wifi_pass, &len);
        len = sizeof(cfg->ap_ssid);
        nvs_get_str(h, "ap_ssid", cfg->ap_ssid, &len);
        len = sizeof(cfg->ap_pass);
        nvs_get_str(h, "ap_pass", cfg->ap_pass, &len);
        uint8_t v = 90;
        if (nvs_get_u8(h, "bright", &v) == ESP_OK && v >= 10 && v <= 100) cfg->brightness = v;
        if (nvs_get_u8(h, "hflip", &v) == ESP_OK) cfg->hflip = (v != 0);
        if (nvs_get_u8(h, "vflip", &v) == ESP_OK) cfg->vflip = (v != 0);
        if (nvs_get_u8(h, "blob_pre", &v) == ESP_OK) cfg->blob_preset = v;
        nvs_close(h);
    }
}

esp_err_t maix_cfg_save(const maix_cfg_t *cfg)
{
    if (!cfg) return ESP_ERR_INVALID_ARG;
    s_cfg = *cfg;
    nvs_handle_t h;
    esp_err_t err = nvs_open("maixos", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    nvs_set_str(h, "sta_ssid", cfg->wifi_ssid);
    nvs_set_str(h, "sta_pass", cfg->wifi_pass);
    nvs_set_str(h, "ap_ssid", cfg->ap_ssid);
    nvs_set_str(h, "ap_pass", cfg->ap_pass);
    nvs_set_u8(h, "bright", cfg->brightness);
    nvs_set_u8(h, "hflip", cfg->hflip ? 1 : 0);
    nvs_set_u8(h, "vflip", cfg->vflip ? 1 : 0);
    nvs_set_u8(h, "blob_pre", cfg->blob_preset);
    err = nvs_commit(h);
    nvs_close(h);
    return err;
}

maix_cfg_t *maix_cfg_get(void)
{
    return &s_cfg;
}

esp_err_t maix_hw_init(lv_display_t **out_disp)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    maix_cfg_load(&s_cfg);
    s_brightness = s_cfg.brightness;

    /* Mount SPIFFS (format on first boot) so internal scripts always work */
    esp_vfs_spiffs_conf_t spiffs_cfg = {
        .base_path = MAIX_SPIFFS_ROOT,
        .partition_label = "storage",
        .max_files = 10,
        .format_if_mount_failed = true,
    };
    if (esp_vfs_spiffs_register(&spiffs_cfg) == ESP_OK) {
        s_spiffs_mounted = true;
        ESP_LOGI(TAG, "SPIFFS mounted at %s", MAIX_SPIFFS_ROOT);
    } else {
        ESP_LOGW(TAG, "SPIFFS mount failed");
    }

    /* Initialize USB 2.0 High-Speed Data port (CDC-NCM USB-LAN + Dual-LUN MSC P4/SD Drives)
     * and mount /p4disk and /sdcard locally for P4 apps */
    maix_usb_init();
    s_sd_mounted = maix_usb_is_sd_local();
    if (s_sd_mounted) {
        ESP_LOGI(TAG, "microSD mounted at %s (USB MSC LUN 1 ready)", MAIX_SD_ROOT);
    } else {
        ESP_LOGW(TAG, "microSD not inserted or mount failed (using /p4disk & SPIFFS)");
    }

    /* Enable LCD + Camera power rail and start LVGL 9 + ST7789 + Encoder + Nav buttons */
    bsp_feature_enable(BSP_FEATURE_LCD, true);
    lv_display_t *disp = bsp_display_start();
    if (!disp) {
        ESP_LOGE(TAG, "bsp_display_start failed");
        return ESP_FAIL;
    }
    bsp_display_brightness_set(s_brightness);
    if (out_disp) *out_disp = disp;

    /* Flash / Fill LED on GPIO 23 via LEDC hardware PWM (Timer 0, Ch 2 — LCD BL uses Timer 1, Ch 1) */
    const ledc_timer_config_t flash_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    const ledc_channel_config_t flash_ch = {
        .gpio_num = BSP_LED_1_IO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_2,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    if (ledc_timer_config(&flash_timer) == ESP_OK && ledc_channel_config(&flash_ch) == ESP_OK) {
        s_led_pwm_ready = true;
        maix_hw_set_led_pct(0);
    }

    /* Button 1 (GPIO 35) -> Back / Menu / Capture */
    button_handle_t btns[BSP_BUTTON_NUM] = {0};
    int btn_cnt = 0;
    if (bsp_iot_button_create(btns, &btn_cnt, BSP_BUTTON_NUM) == ESP_OK && btn_cnt > 0) {
        iot_button_register_cb(btns[BSP_BUTTON_1], BUTTON_SINGLE_CLICK, NULL, back_btn_single_cb, NULL);
        iot_button_register_cb(btns[BSP_BUTTON_1], BUTTON_LONG_PRESS_START, NULL, back_btn_long_cb, NULL);
    }

    /* Battery voltage ADC */
    if (bsp_voltage_init() == ESP_OK) {
        s_bat_inited = true;
    }

    maix_hw_seed_default_scripts();
    return ESP_OK;
}

bool maix_hw_sd_mounted(void) { return maix_usb_is_sd_local(); }
bool maix_hw_spiffs_mounted(void) { return s_spiffs_mounted; }
const char *maix_hw_storage_root(void)
{
    if (maix_usb_is_sd_local()) return MAIX_SD_ROOT;
    if (maix_usb_is_p4_local()) return MAIX_P4_DISK_ROOT;
    return MAIX_SPIFFS_ROOT;
}

esp_err_t maix_hw_set_brightness(int percent)
{
    if (percent < 5) percent = 5;
    if (percent > 100) percent = 100;
    s_brightness = percent;
    s_cfg.brightness = (uint8_t)percent;
    return bsp_display_brightness_set(percent);
}

int maix_hw_get_brightness(void) { return s_brightness; }

esp_err_t maix_hw_set_led_pct(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    s_led_pct = percent;
    s_led_on = (percent > 0);
    s_cfg.led_on = s_led_on;
    if (s_led_pwm_ready) {
        uint32_t duty = (uint32_t)((1023 * percent) / 100);
        esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, duty);
        if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
        return err;
    }
    return ESP_OK;
}

int maix_hw_get_led_pct(void) { return s_led_pct; }

int maix_hw_cycle_led_pct(void)
{
    /* OFF -> 100% -> 60% -> 30% -> OFF */
    int next = 0;
    if (s_led_pct == 0)       next = 100;
    else if (s_led_pct >= 80) next = 60;
    else if (s_led_pct >= 45) next = 30;
    else                      next = 0;
    maix_hw_set_led_pct(next);
    return next;
}

esp_err_t maix_hw_set_led(bool on)
{
    return maix_hw_set_led_pct(on ? 100 : 0);
}

bool maix_hw_get_led(void) { return s_led_on; }

int maix_hw_battery_mv(void)
{
    if (!s_bat_inited) return -1;
    return bsp_voltage_battery_get();
}

int maix_hw_battery_pct(void)
{
    int mv = maix_hw_battery_mv();
    if (mv <= 0) return -1;
    if (mv >= 4150) return 100;
    if (mv <= 3300) return 0;
    return (mv - 3300) * 100 / (4150 - 3300);
}

esp_err_t maix_hw_mic_init(void)
{
    if (s_mic_opened) return ESP_OK;
    if (!s_mic_dev) {
        s_mic_dev = bsp_audio_codec_microphone_init();
        if (!s_mic_dev) {
            ESP_LOGW(TAG, "bsp_audio_codec_microphone_init failed");
            return ESP_FAIL;
        }
    }
    esp_codec_dev_sample_info_t fs = {
        .sample_rate = 16000,
        .channel = 1,
        .bits_per_sample = 16,
    };
    esp_err_t err = esp_codec_dev_open(s_mic_dev, &fs);
    if (err == ESP_OK) {
        esp_codec_dev_set_in_gain(s_mic_dev, 24.0f);
        s_mic_opened = true;
    }
    return err;
}

bool maix_hw_mic_ready(void) { return s_mic_opened; }

int maix_hw_mic_read(int16_t *samples, size_t max_samples)
{
    if (!s_mic_opened && maix_hw_mic_init() != ESP_OK) return -1;
    if (!samples || max_samples == 0) return 0;
    if (esp_codec_dev_read(s_mic_dev, samples, (int)(max_samples * sizeof(int16_t))) == ESP_OK) {
        return (int)max_samples;
    }
    return -1;
}

float maix_hw_mic_rms(int16_t *waveform_out, size_t waveform_len)
{
    static int16_t buf[256];
    int n = maix_hw_mic_read(buf, 256);
    if (n <= 0) return 0.0f;
    double sum = 0.0;
    for (int i = 0; i < n; i++) {
        double v = (double)buf[i];
        sum += v * v;
    }
    if (waveform_out && waveform_len > 0) {
        for (size_t i = 0; i < waveform_len; i++) {
            waveform_out[i] = buf[(i * (size_t)n) / waveform_len];
        }
    }
    return (float)(sqrt(sum / (double)n) / 32768.0);
}

esp_err_t maix_hw_mic_record_wav(const char *path, uint32_t duration_ms)
{
    if (!path || duration_ms == 0) return ESP_ERR_INVALID_ARG;
    if (!s_mic_opened && maix_hw_mic_init() != ESP_OK) return ESP_FAIL;

    FILE *f = fopen(path, "wb");
    if (!f) return ESP_FAIL;

    const uint32_t sr = 16000;
    const uint32_t total_samples = (sr * duration_ms) / 1000;
    const uint32_t data_bytes = total_samples * 2;
    const uint32_t riff_sz = 36 + data_bytes;

    uint8_t hdr[44] = {
        'R','I','F','F',
        (uint8_t)(riff_sz), (uint8_t)(riff_sz >> 8), (uint8_t)(riff_sz >> 16), (uint8_t)(riff_sz >> 24),
        'W','A','V','E','f','m','t',' ',
        16,0,0,0, 1,0, 1,0,
        (uint8_t)(sr), (uint8_t)(sr >> 8), (uint8_t)(sr >> 16), (uint8_t)(sr >> 24),
        (uint8_t)(sr*2), (uint8_t)((sr*2) >> 8), (uint8_t)((sr*2) >> 16), (uint8_t)((sr*2) >> 24),
        2,0, 16,0,
        'd','a','t','a',
        (uint8_t)(data_bytes), (uint8_t)(data_bytes >> 8), (uint8_t)(data_bytes >> 16), (uint8_t)(data_bytes >> 24),
    };
    fwrite(hdr, 1, sizeof(hdr), f);

    int16_t chunk[512];
    uint32_t rem = total_samples;
    while (rem > 0) {
        size_t take = rem > 512 ? 512 : rem;
        if (maix_hw_mic_read(chunk, take) <= 0) break;
        fwrite(chunk, sizeof(int16_t), take, f);
        rem -= (uint32_t)take;
    }
    fclose(f);
    return ESP_OK;
}

static void write_if_missing(const char *path, const char *content)
{
    struct stat st;
    if (stat(path, &st) == 0) return;
    FILE *f = fopen(path, "wb");
    if (!f) return;
    fwrite(content, 1, strlen(content), f);
    fclose(f);
}

void maix_hw_seed_default_scripts(void)
{
    static const char *k_hello =
        "from maix import camera, display, image, app, time\n"
        "\n"
        "cam = camera.Camera(320, 240)\n"
        "disp = display.Display()\n"
        "while not app.need_exit():\n"
        "    img = cam.read()\n"
        "    img.draw_string(6, 6, f'MaixPy P4-EYE {time.fps():.1f}fps', image.COLOR_GREEN)\n"
        "    img.draw_rect(40, 30, 240, 180, image.COLOR_YELLOW, 2)\n"
        "    disp.show(img)\n";

    static const char *k_face =
        "from maix import camera, display, image, nn, comm, app, time\n"
        "\n"
        "cam = camera.Camera(320, 240)\n"
        "disp = display.Display()\n"
        "detector = nn.Retinaface(model='face')\n"
        "proto = comm.CommProtocol()\n"
        "while not app.need_exit():\n"
        "    img = cam.read()\n"
        "    objs = detector.detect(img, conf_th=0.5)\n"
        "    for o in objs:\n"
        "        img.draw_rect(o.x, o.y, o.w, o.h, image.COLOR_GREEN, 2)\n"
        "        img.draw_string(o.x, max(0, o.y - 12), f'face {o.score:.2f}', image.COLOR_GREEN)\n"
        "        if o.points:\n"
        "            img.draw_keypoints(o.points, image.COLOR_YELLOW, 3)\n"
        "    img.draw_string(6, 6, f'Faces:{len(objs)} {time.fps():.1f}fps', image.COLOR_WHITE)\n"
        "    disp.show(img)\n";

    static const char *k_blobs =
        "from maix import camera, display, image, app, time\n"
        "\n"
        "cam = camera.Camera(320, 240)\n"
        "disp = display.Display()\n"
        "# LAB threshold for bright red objects\n"
        "thresholds = [[20, 80, 25, 90, 5, 70]]\n"
        "while not app.need_exit():\n"
        "    img = cam.read()\n"
        "    blobs = img.find_blobs(thresholds, area_threshold=180)\n"
        "    for b in blobs:\n"
        "        img.draw_rect(b[0], b[1], b[2], b[3], image.COLOR_RED, 2)\n"
        "        img.draw_cross(b[4], b[5], image.COLOR_YELLOW, 5)\n"
        "    img.draw_string(6, 6, f'Blobs:{len(blobs)} {time.fps():.1f}fps', image.COLOR_WHITE)\n"
        "    disp.show(img)\n";

    static const char *k_line =
        "from maix import camera, display, image, app, time\n"
        "\n"
        "cam = camera.Camera(320, 240)\n"
        "disp = display.Display()\n"
        "while not app.need_exit():\n"
        "    img = cam.read()\n"
        "    lines = img.find_lines(threshold=40)\n"
        "    for l in lines:\n"
        "        img.draw_line(l[0], l[1], l[2], l[3], image.COLOR_GREEN, 2)\n"
        "    img.draw_string(6, 6, f'Lines:{len(lines)} {time.fps():.1f}fps', image.COLOR_WHITE)\n"
        "    disp.show(img)\n";

    static const char *k_tinyml =
        "from maix import camera, display, image, nn, app, time\n"
        "\n"
        "cam = camera.Camera(320, 240)\n"
        "disp = display.Display()\n"
        "models = nn.list_models()\n"
        "print('Available TinyML models:', models)\n"
        "# Pick first custom .espdl/.tflite/.mud model if present, else built-in face\n"
        "path = models[2]['path'] if len(models) > 2 else 'face'\n"
        "mdl = nn.Model(path)\n"
        "info = mdl.info()\n"
        "print('Loaded:', info)\n"
        "while not app.need_exit():\n"
        "    img = cam.read()\n"
        "    if info['task'] == 'classify':\n"
        "        res = mdl.classify(img, top_k=3)\n"
        "        for i, c in enumerate(res):\n"
        "            img.draw_string(6, 6 + i * 14, f'{c.label}: {c.score*100:.0f}%', image.COLOR_GREEN if i == 0 else image.COLOR_WHITE)\n"
        "    elif info['task'] == 'detect':\n"
        "        for o in mdl.detect(img, conf_th=0.45):\n"
        "            img.draw_rect(o.x, o.y, o.w, o.h, image.COLOR_GREEN, 2)\n"
        "            img.draw_string(o.x, max(0, o.y - 12), f'{o.label} {o.score:.2f}', image.COLOR_GREEN)\n"
        "    else:\n"
        "        out = mdl.infer(None)\n"
        "        img.draw_string(6, 6, f'RAW[{len(out)}] {out[:3]}', image.COLOR_CYAN)\n"
        "    disp.show(img)\n";

    static const char *k_radar =
        "from maix import camera, display, image, radar, app\n"
        "\n"
        "cam = camera.Camera(320, 240)\n"
        "disp = display.Display()\n"
        "radar.open()  # Switch USB 2.0 OTG to MR60FDA2 60GHz Radar Host\n"
        "while not app.need_exit():\n"
        "    img = cam.read()\n"
        "    r = radar.read()\n"
        "    col = image.COLOR_RED if r['fall'] else (image.COLOR_GREEN if r['presence'] else image.COLOR_CYAN)\n"
        "    img.draw_string(44, 8, f\"{r['model']} {'HUMAN' if r['presence'] else 'CLEAR'} {r['dist_cm']}cm\", col)\n"
        "    img.draw_string(44, 24, f\"Vel:{r['vel_cms']:+d}cm/s E:{r['energy']} Lux:{r['lux']}\", image.COLOR_WHITE)\n"
        "    if r['fall']:\n"
        "        img.draw_rect(48, 96, 224, 32, image.COLOR_RED, 2)\n"
        "        img.draw_string(64, 106, 'FALL DETECTED!', image.COLOR_RED)\n"
        "    disp.show(img)\n";

    if (s_spiffs_mounted) {
        write_if_missing(MAIX_SPIFFS_ROOT "/hello_vision.py", k_hello);
        write_if_missing(MAIX_SPIFFS_ROOT "/face_ai_demo.py", k_face);
        write_if_missing(MAIX_SPIFFS_ROOT "/color_blobs.py", k_blobs);
        write_if_missing(MAIX_SPIFFS_ROOT "/line_follower.py", k_line);
        write_if_missing(MAIX_SPIFFS_ROOT "/tinyml_demo.py", k_tinyml);
        write_if_missing(MAIX_SPIFFS_ROOT "/radar_60ghz_demo.py", k_radar);
    }
    if (s_sd_mounted) {
        write_if_missing(MAIX_SD_ROOT "/scripts/hello_vision.py", k_hello);
        write_if_missing(MAIX_SD_ROOT "/scripts/face_ai_demo.py", k_face);
        write_if_missing(MAIX_SD_ROOT "/scripts/color_blobs.py", k_blobs);
        write_if_missing(MAIX_SD_ROOT "/scripts/line_follower.py", k_line);
        write_if_missing(MAIX_SD_ROOT "/scripts/tinyml_demo.py", k_tinyml);
        write_if_missing(MAIX_SD_ROOT "/scripts/radar_60ghz_demo.py", k_radar);
    }
}

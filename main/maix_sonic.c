#include "maix_sonic.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "maix_comm.h"
#include "maix_cv.h"
#include "maix_hw.h"
#include "soniccrypt_proto.h"

static const char *TAG = "maix_sonic";

#define SONIC_SR_HZ        16000U
#define SONIC_MAX_WAV_SAMP (SONIC_SR_HZ * 22U) /* up to 22 s @ 16 kHz (~704 KB in PSRAM) */
#define SONIC_WF_W         228
#define SONIC_WF_H         40

static const char *const k_text_presets[4] = {
    "AIcam P4-EYE!",
    "ALERT OBJECT",
    "DROP AT 21:30",
    "SONIC IMG+TXT",
};

static const char *const k_key_presets[4] = {
    "SECRET42",
    "SONIC99",
    "WATCH01",
    "WRONGKEY",
};

static SemaphoreHandle_t s_mtx = NULL;
static volatile bool s_active = false;
static bool s_image_mode = true;
static int s_img_src_idx = 0;   /* 0=Live Cam, 1..4=Built-in art */
static int s_txt_src_idx = 0;   /* 0..3=Preset, 4=Custom */
static int s_key_idx = 0;

static char s_key[25] = "SECRET42";
static char s_tx_msg[65] = "AIcam P4-EYE!";
static char s_rx_msg[65] = "(Listening 4.7-7.3kHz...)";
static char s_status[80] = "Wheel=Src  Click=Enc WAV  B1=Mode";
static char s_wav_path[96] = "";

static sc_image24_t s_tx_img;
static sc_image24_t s_rx_img;
static bool s_has_rx_img = false;

static int16_t *s_wav_pcm = NULL;
static size_t s_wav_samples = 0;
static volatile bool s_loopback_req = false;
static size_t s_loopback_pos = 0;

static sc_rx_modem_t *s_rx_modem = NULL;
static uint16_t *s_wf_fb = NULL;   /* SONIC_WF_W * SONIC_WF_H RGB565 */

static int s_peak_freq_hz = 0;
static float s_peak_snr = 0.0f;
static uint32_t s_rx_text_ok = 0;
static uint32_t s_rx_img_ok = 0;
static uint32_t s_rx_bad_key = 0;
static uint8_t s_rx_chunk_mask = 0;
static uint32_t s_saved_bmp_seq = 0;

static uint16_t wf_lut_rgb565(uint8_t val)
{
    uint8_t r = 0, g = 0, b = 0;
    if (val < 16) {
        b = (uint8_t)(val + 10);
    } else if (val < 96) {
        uint8_t t = (uint8_t)((val - 16) * 3);
        g = (uint8_t)(t / 2);
        b = (uint8_t)(24 + (t * 3) / 4);
    } else if (val < 180) {
        uint8_t t = (uint8_t)((val - 96) * 3);
        r = (uint8_t)(t / 2);
        g = (uint8_t)(120 + t / 2);
        b = 225;
    } else {
        uint8_t t = (uint8_t)((val - 180) * 3);
        int ri = 130 + t;
        int bi = 235 - t;
        r = (uint8_t)(ri > 255 ? 255 : ri);
        g = 248;
        b = (uint8_t)(bi < 60 ? 60 : bi);
    }
    return MAIX_RGB565(r, g, b);
}

static void push_waterfall_row_u8(const uint8_t wf_row[SC_WF_BINS])
{
    if (!s_wf_fb) return;
    memmove(s_wf_fb + SONIC_WF_W, s_wf_fb, (size_t)SONIC_WF_W * (SONIC_WF_H - 1) * sizeof(uint16_t));
    for (int x = 0; x < SONIC_WF_W; x++) {
        int idx = (x * (SC_WF_BINS - 1)) / (SONIC_WF_W - 1);
        s_wf_fb[x] = wf_lut_rgb565(wf_row[idx]);
    }
}

static void ensure_sonic_dir(char *dir_out, size_t dir_cap)
{
    if (maix_hw_sd_mounted()) {
        snprintf(dir_out, dir_cap, "%s/sonic_crypt", MAIX_SD_ROOT);
        struct stat st;
        if (stat(dir_out, &st) != 0) {
            mkdir(dir_out, 0775);
        }
    } else {
        snprintf(dir_out, dir_cap, "%s", MAIX_SPIFFS_ROOT);
    }
}

static void save_rx_bmp(const sc_image24_t *img)
{
    char dir[64];
    ensure_sonic_dir(dir, sizeof(dir));
    char path[96];
    if (maix_hw_sd_mounted()) {
        snprintf(path, sizeof(path), "%s/rx_img_%02lu.bmp", dir, (unsigned long)(++s_saved_bmp_seq % 100U));
    } else {
        snprintf(path, sizeof(path), "%s/sonic_rx.bmp", dir);
    }
    if (sc_image24_save_bmp96(path, img)) {
        ESP_LOGI(TAG, "Saved received 24x24->96x96 BMP to %s", path);
    }
}

static void sonic_rx_task(void *arg)
{
    (void)arg;
    int16_t *pcm = (int16_t *)heap_caps_malloc(512 * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pcm) {
        vTaskDelete(NULL);
        return;
    }

    uint32_t prev_txt_cnt = 0;
    uint32_t prev_img_cnt = 0;
    uint8_t  prev_mask = 0;
    uint32_t prev_wf_seq = 0;
    sc_rx_status_t prev_st = SC_RX_IDLE;

    while (1) {
        if (!s_active) {
            vTaskDelay(pdMS_TO_TICKS(60));
            continue;
        }

        char key_snap[25];
        bool do_loop = false;
        size_t lb_chunk = 0;

        xSemaphoreTake(s_mtx, portMAX_DELAY);
        snprintf(key_snap, sizeof(key_snap), "%s", s_key);
        if (s_loopback_req && s_wav_pcm && s_loopback_pos < s_wav_samples) {
            do_loop = true;
            lb_chunk = s_wav_samples - s_loopback_pos;
            if (lb_chunk > 512) lb_chunk = 512;
            memcpy(pcm, s_wav_pcm + s_loopback_pos, lb_chunk * sizeof(int16_t));
            s_loopback_pos += lb_chunk;
            if (s_loopback_pos >= s_wav_samples) {
                s_loopback_req = false;
            }
        } else {
            s_loopback_req = false;
        }
        xSemaphoreGive(s_mtx);

        int got = 0;
        if (do_loop) {
            got = (int)lb_chunk;
            vTaskDelay(pdMS_TO_TICKS(18));
        } else {
            if (!maix_hw_mic_ready()) {
                maix_hw_mic_init();
            }
            got = maix_hw_mic_read(pcm, 512);
        }

        if (got <= 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* Feed in 128-sample hops so every state transition is caught immediately */
        int off = 0;
        while (off < got) {
            int step = (got - off > 128) ? 128 : (got - off);
            sc_rx_modem_feed_i16(s_rx_modem, pcm + off, (size_t)step, key_snap);

            bool new_txt = (s_rx_modem->text_rx_count != prev_txt_cnt);
            bool new_img = (s_rx_modem->img_rx_count != prev_img_cnt);
            bool new_part = (s_rx_modem->rx_img_chunk_mask != prev_mask && s_rx_modem->rx_img_chunk_mask != 0);
            bool new_bad = (s_rx_modem->status == SC_RX_WRONG_KEY && prev_st != SC_RX_WRONG_KEY);

            prev_txt_cnt = s_rx_modem->text_rx_count;
            prev_img_cnt = s_rx_modem->img_rx_count;
            prev_mask = s_rx_modem->rx_img_chunk_mask;
            prev_st = s_rx_modem->status;

            if (new_txt || new_img || new_part || new_bad || s_rx_modem->wf_seq != prev_wf_seq) {
                sc_image24_t img_to_save;
                bool do_save_bmp = false;
                char comm_txt[96] = {0};

                xSemaphoreTake(s_mtx, portMAX_DELAY);
                s_peak_freq_hz = (int)s_rx_modem->peak_freq_hz;
                s_peak_snr = s_rx_modem->peak_snr;
                if (s_rx_modem->wf_seq != prev_wf_seq) {
                    prev_wf_seq = s_rx_modem->wf_seq;
                    push_waterfall_row_u8(s_rx_modem->wf_row);
                }
                if (new_part) {
                    s_rx_chunk_mask = s_rx_modem->rx_img_chunk_mask;
                    s_rx_img = s_rx_modem->rx_img;
                    s_has_rx_img = true;
                    int cgot = 0;
                    for (int b = 0; b < 4; b++) if (s_rx_chunk_mask & (1U << b)) cgot++;
                    snprintf(s_status, sizeof(s_status), "RX SSTV IMG [%d/4] (%s)",
                             cgot, sc_band_short_name(s_rx_modem->last_rx_band));
                }
                if (new_img) {
                    s_rx_img_ok = s_rx_modem->img_rx_count;
                    s_rx_chunk_mask = 0x0FU;
                    s_rx_img = s_rx_modem->rx_img;
                    img_to_save = s_rx_img;
                    s_has_rx_img = true;
                    do_save_bmp = true;
                    snprintf(s_rx_msg, sizeof(s_rx_msg), "[IMG #%lu 24x24] KEY:%s",
                             (unsigned long)s_rx_img_ok, key_snap);
                    snprintf(s_status, sizeof(s_status), "RX IMAGE OK! Saved BMP");
                }
                if (new_txt) {
                    s_rx_text_ok = s_rx_modem->text_rx_count;
                    snprintf(s_rx_msg, sizeof(s_rx_msg), "%s", s_rx_modem->last_text);
                    snprintf(s_status, sizeof(s_status), "RX TEXT OK (%s)",
                             sc_band_short_name(s_rx_modem->last_rx_band));
                    snprintf(comm_txt, sizeof(comm_txt), "SONIC_TXT:%s", s_rx_modem->last_text);
                }
                if (new_bad) {
                    s_rx_bad_key++;
                    snprintf(s_rx_msg, sizeof(s_rx_msg), "[AUTH FAIL: KEY '%s']", key_snap);
                    snprintf(s_status, sizeof(s_status), "WRONG AES KEY!");
                }
                xSemaphoreGive(s_mtx);

                if (comm_txt[0]) {
                    maix_comm_report_text(0x28, comm_txt);
                }
                if (do_save_bmp) {
                    save_rx_bmp(&img_to_save);
                    maix_comm_report_text(0x29, "SONIC_IMG:24x24_OK");
                }
            }
            off += step;
        }
    }
}

esp_err_t maix_sonic_init(void)
{
    if (s_mtx) return ESP_OK;
    s_mtx = xSemaphoreCreateMutex();
    s_rx_modem = (sc_rx_modem_t *)heap_caps_calloc(1, sizeof(sc_rx_modem_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wf_fb = (uint16_t *)heap_caps_calloc(SONIC_WF_W * SONIC_WF_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_mtx || !s_rx_modem || !s_wf_fb) {
        ESP_LOGE(TAG, "Failed to allocate SonicCrypt buffers");
        return ESP_ERR_NO_MEM;
    }
    sc_rx_modem_init(s_rx_modem, SONIC_SR_HZ, SC_BAND_CROSS_6K);
    sc_image24_load_preset(&s_tx_img, 0);
    sc_image24_load_preset(&s_rx_img, 0);

    uint16_t bg = wf_lut_rgb565(0);
    for (int i = 0; i < SONIC_WF_W * SONIC_WF_H; i++) {
        s_wf_fb[i] = bg;
    }

    xTaskCreatePinnedToCore(sonic_rx_task, "maix_sonic_rx", 8192, NULL, 5, NULL, 0);
    ESP_LOGI(TAG, "SonicCrypt 16kHz (4.75-7.25kHz Cross-Device MFSK) ready");
    return ESP_OK;
}

void maix_sonic_set_app_active(bool active)
{
    if (!s_mtx) maix_sonic_init();
    if (active && !s_active && s_rx_modem) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        sc_rx_modem_init(s_rx_modem, SONIC_SR_HZ, SC_BAND_CROSS_6K);
        xSemaphoreGive(s_mtx);
    }
    s_active = active;
}

bool maix_sonic_is_app_active(void)
{
    return s_active;
}

void maix_sonic_toggle_mode(char *toast, size_t toast_cap)
{
    if (!s_mtx) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_image_mode = !s_image_mode;
    snprintf(s_status, sizeof(s_status), "Mode: %s | ENC=Enc WAV",
             s_image_mode ? "IMAGE 24x24" : "TEXT AES-128");
    if (toast && toast_cap > 0) {
        snprintf(toast, toast_cap, "Sonic Mode: %s", s_image_mode ? "IMAGE 24x24" : "TEXT");
    }
    xSemaphoreGive(s_mtx);
}

void maix_sonic_step_source(int delta, char *toast, size_t toast_cap)
{
    if (!s_mtx) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_image_mode) {
        s_img_src_idx = (s_img_src_idx + delta + 5) % 5;
        if (s_img_src_idx > 0) {
            sc_image24_load_preset(&s_tx_img, s_img_src_idx - 1);
        }
        static const char *const k_inames[5] = {
            "LIVE CAMERA", "ART: PADLOCK", "ART: HEART", "ART: SMILEY", "ART: RADAR"
        };
        snprintf(s_status, sizeof(s_status), "Img Src: %s", k_inames[s_img_src_idx]);
        if (toast && toast_cap > 0) {
            snprintf(toast, toast_cap, "TX Img: %s", k_inames[s_img_src_idx]);
        }
    } else {
        s_txt_src_idx = (s_txt_src_idx + delta + 4) % 4;
        snprintf(s_tx_msg, sizeof(s_tx_msg), "%s", k_text_presets[s_txt_src_idx]);
        snprintf(s_status, sizeof(s_status), "Msg: %s", s_tx_msg);
        if (toast && toast_cap > 0) {
            snprintf(toast, toast_cap, "Msg: %s", s_tx_msg);
        }
    }
    xSemaphoreGive(s_mtx);
}

void maix_sonic_cycle_key(char *toast, size_t toast_cap)
{
    if (!s_mtx) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_key_idx = (s_key_idx + 1) % 4;
    snprintf(s_key, sizeof(s_key), "%s", k_key_presets[s_key_idx]);
    snprintf(s_status, sizeof(s_status), "AES Key: %s", s_key);
    if (toast && toast_cap > 0) {
        snprintf(toast, toast_cap, "AES Key: %s", s_key);
    }
    xSemaphoreGive(s_mtx);
}

esp_err_t maix_sonic_encrypt_to_wav(char *toast, size_t toast_cap)
{
    if (!s_mtx) return ESP_ERR_INVALID_STATE;

    bool img_mode;
    sc_image24_t img_snap;
    char msg_snap[65];
    char key_snap[25];

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    img_mode = s_image_mode;
    img_snap = s_tx_img;
    snprintf(msg_snap, sizeof(msg_snap), "%s", s_tx_msg);
    snprintf(key_snap, sizeof(key_snap), "%s", s_key);
    xSemaphoreGive(s_mtx);

    int16_t *pcm = (int16_t *)heap_caps_malloc(SONIC_MAX_WAV_SAMP * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!pcm) return ESP_ERR_NO_MEM;

    uint32_t rnd = esp_random();
    uint8_t nonce3[3] = {
        (uint8_t)(rnd & 0xFFU),
        (uint8_t)((rnd >> 8) & 0xFFU),
        (uint8_t)((rnd >> 16) & 0xFFU),
    };

    size_t gen = 0;
    if (img_mode) {
        uint16_t img_id = (uint16_t)((rnd & 0xFFFEU) | 1U);
        gen = sc_synth_image_pcm(&img_snap, img_id, key_snap,
                                 SC_BAND_CROSS_6K, SONIC_SR_HZ, pcm, SONIC_MAX_WAV_SAMP);
    } else {
        char hex_prev[28] = {0};
        gen = sc_synth_text_pcm(msg_snap, key_snap, nonce3,
                                SC_BAND_CROSS_6K, SONIC_SR_HZ, pcm, SONIC_MAX_WAV_SAMP, hex_prev);
    }

    if (gen == 0) {
        heap_caps_free(pcm);
        return ESP_FAIL;
    }

    char dir[64];
    ensure_sonic_dir(dir, sizeof(dir));
    char path[96];
    snprintf(path, sizeof(path), "%s/%s", dir,
             maix_hw_sd_mounted() ? "latest.wav" : "sonic.wav");
    bool wrote_file = sc_save_wav_mono16(path, pcm, gen, SONIC_SR_HZ);

    float dur_s = (float)gen / (float)SONIC_SR_HZ;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_wav_pcm) heap_caps_free(s_wav_pcm);
    s_wav_pcm = pcm;
    s_wav_samples = gen;
    snprintf(s_wav_path, sizeof(s_wav_path), "%s", wrote_file ? path : "/sonic/latest.wav");
    snprintf(s_status, sizeof(s_status), "WAV %.1fs READY (/sonic | B2=Test)", (double)dur_s);
    if (toast && toast_cap > 0) {
        snprintf(toast, toast_cap, "Encrypted %s WAV (%.1fs)!",
                 img_mode ? "24x24 IMG" : "TEXT", (double)dur_s);
    }
    xSemaphoreGive(s_mtx);

    ESP_LOGI(TAG, "Synthesized %s WAV: %u samples (%.2fs) -> %s",
             img_mode ? "IMAGE" : "TEXT", (unsigned)gen, (double)dur_s, path);
    return ESP_OK;
}

void maix_sonic_trigger_loopback(char *toast, size_t toast_cap)
{
    if (!s_mtx) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (!s_wav_pcm || s_wav_samples == 0) {
        xSemaphoreGive(s_mtx);
        if (maix_sonic_encrypt_to_wav(NULL, 0) != ESP_OK) {
            if (toast && toast_cap > 0) snprintf(toast, toast_cap, "WAV synth failed");
            return;
        }
        xSemaphoreTake(s_mtx, portMAX_DELAY);
    }
    if (s_rx_modem) sc_rx_modem_init(s_rx_modem, SONIC_SR_HZ, SC_BAND_CROSS_6K);
    s_rx_chunk_mask = 0;
    s_loopback_pos = 0;
    s_loopback_req = true;
    snprintf(s_status, sizeof(s_status), "Loopback Acoustic Decode...");
    if (toast && toast_cap > 0) {
        snprintf(toast, toast_cap, "Loopback Decoding WAV...");
    }
    xSemaphoreGive(s_mtx);
}

void maix_sonic_set_text_and_key(const char *msg, const char *key, int force_image_mode)
{
    if (!s_mtx) maix_sonic_init();
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (msg && msg[0]) {
        snprintf(s_tx_msg, sizeof(s_tx_msg), "%s", msg);
        s_txt_src_idx = 4;
    }
    if (key && key[0]) {
        snprintf(s_key, sizeof(s_key), "%s", key);
    }
    if (force_image_mode == 0) s_image_mode = false;
    else if (force_image_mode == 1) s_image_mode = true;
    xSemaphoreGive(s_mtx);
}

void maix_sonic_get_state(maix_sonic_state_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_mtx) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    out->active = s_active;
    out->image_mode = s_image_mode;
    out->source_idx = s_image_mode ? s_img_src_idx : s_txt_src_idx;
    snprintf(out->key, sizeof(out->key), "%s", s_key);
    snprintf(out->tx_msg, sizeof(out->tx_msg), "%s", s_tx_msg);
    snprintf(out->rx_msg, sizeof(out->rx_msg), "%s", s_rx_msg);
    snprintf(out->status, sizeof(out->status), "%s", s_status);
    snprintf(out->wav_path, sizeof(out->wav_path), "%s", s_wav_path);
    out->wav_bytes = s_wav_samples ? (uint32_t)(44U + s_wav_samples * 2U) : 0U;
    out->wav_dur_s = (float)s_wav_samples / (float)SONIC_SR_HZ;
    out->peak_freq_hz = s_peak_freq_hz;
    out->noise_rms = s_peak_snr;
    out->rx_text_ok = s_rx_text_ok;
    out->rx_img_ok = s_rx_img_ok;
    out->rx_bad_key = s_rx_bad_key;
    out->rx_chunk_mask = s_rx_chunk_mask;
    for (int y = 0; y < 24; y++) {
        for (int x = 0; x < 24; x++) {
            out->tx_pixels[y * 24 + x] = sc_image24_get_px(&s_tx_img, x, y);
            out->rx_pixels[y * 24 + x] = sc_image24_get_px(&s_rx_img, x, y);
        }
    }
    xSemaphoreGive(s_mtx);
}

bool maix_sonic_copy_wav_bytes(uint8_t **out_buf, size_t *out_len)
{
    if (!out_buf || !out_len || !s_mtx) return false;
    *out_buf = NULL;
    *out_len = 0;

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (!s_wav_pcm || s_wav_samples == 0) {
        xSemaphoreGive(s_mtx);
        if (maix_sonic_encrypt_to_wav(NULL, 0) != ESP_OK) return false;
        xSemaphoreTake(s_mtx, portMAX_DELAY);
    }
    if (!s_wav_pcm || s_wav_samples == 0) {
        xSemaphoreGive(s_mtx);
        return false;
    }
    uint32_t data_sz = (uint32_t)(s_wav_samples * sizeof(int16_t));
    uint32_t riff_sz = 36U + data_sz;
    uint32_t br = SONIC_SR_HZ * 2U;
    size_t total = 44U + data_sz;
    uint8_t *buf = (uint8_t *)heap_caps_malloc(total, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf) {
        uint8_t hdr[44] = {
            'R','I','F','F',
            (uint8_t)riff_sz, (uint8_t)(riff_sz >> 8), (uint8_t)(riff_sz >> 16), (uint8_t)(riff_sz >> 24),
            'W','A','V','E','f','m','t',' ',
            16,0,0,0, 1,0, 1,0,
            (uint8_t)SONIC_SR_HZ, (uint8_t)(SONIC_SR_HZ >> 8), (uint8_t)(SONIC_SR_HZ >> 16), (uint8_t)(SONIC_SR_HZ >> 24),
            (uint8_t)br, (uint8_t)(br >> 8), (uint8_t)(br >> 16), (uint8_t)(br >> 24),
            2,0, 16,0,
            'd','a','t','a',
            (uint8_t)data_sz, (uint8_t)(data_sz >> 8), (uint8_t)(data_sz >> 16), (uint8_t)(data_sz >> 24)
        };
        memcpy(buf, hdr, 44);
        memcpy(buf + 44, s_wav_pcm, data_sz);
        *out_buf = buf;
        *out_len = total;
    }
    xSemaphoreGive(s_mtx);
    return buf != NULL;
}

static void draw_img24_box(uint16_t *fb, int x0, int y0, int scale,
                           const sc_image24_t *img, uint8_t valid_mask, uint16_t border_col)
{
    int box = 24 * scale;
    maix_draw_rect(fb, 320, 240, x0 - 2, y0 - 2, box + 4, box + 4, border_col, 1);
    sc_image24_blit_rgb565(img, valid_mask, fb, 320, x0, y0, scale);
}

void maix_sonic_render_frame(uint16_t *fb_320x240, char *hud_out, size_t hud_cap)
{
    if (!fb_320x240) return;
    if (!s_mtx) maix_sonic_init();

    /* If in IMAGE mode and source == 0 (LIVE CAMERA), quantize current camera frame before overwriting fb! */
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_image_mode && s_img_src_idx == 0) {
        sc_image24_from_rgb565(&s_tx_img, fb_320x240, 320, 240, false);
    }

    bool img_mode = s_image_mode;
    int src_idx = img_mode ? s_img_src_idx : s_txt_src_idx;
    sc_image24_t tx_snap = s_tx_img;
    sc_image24_t rx_snap = s_rx_img;
    bool has_rx_img = s_has_rx_img;
    uint8_t chunk_mask = s_rx_chunk_mask;
    int pk_hz = s_peak_freq_hz;
    uint32_t ok_cnt = s_rx_text_ok + s_rx_img_ok;
    uint32_t bad_cnt = s_rx_bad_key;
    float wav_dur = (float)s_wav_samples / (float)SONIC_SR_HZ;
    char key_snap[25], tx_m[65], rx_m[65], st_m[80];
    snprintf(key_snap, sizeof(key_snap), "%s", s_key);
    snprintf(tx_m, sizeof(tx_m), "%s", s_tx_msg);
    snprintf(rx_m, sizeof(rx_m), "%s", s_rx_msg);
    snprintf(st_m, sizeof(st_m), "%s", s_status);

    /* Background fill */
    maix_draw_filled_rect(fb_320x240, 320, 240, 0, 0, 320, 240, MAIX_RGB565(6, 10, 20));

    /* Copy scrolling waterfall into x=46..273, y=22..61 */
    if (s_wf_fb) {
        for (int wy = 0; wy < SONIC_WF_H; wy++) {
            memcpy(&fb_320x240[(22 + wy) * 320 + 46],
                   &s_wf_fb[wy * SONIC_WF_W],
                   SONIC_WF_W * sizeof(uint16_t));
        }
    }
    xSemaphoreGive(s_mtx);

    /* Top header inside visible x=40..279 */
    maix_draw_filled_rect(fb_320x240, 320, 240, 40, 0, 240, 19, MAIX_RGB565(14, 26, 48));
    maix_draw_string(fb_320x240, 320, 240, 44, 5,
                     img_mode ? "SONIC 6k [IMG]" : "SONIC 6k [TXT]",
                     img_mode ? MAIX_COL_MAGENTA : MAIX_COL_CYAN, 1);
    char ktag[24];
    snprintf(ktag, sizeof(ktag), "K:%.10s", key_snap);
    maix_draw_string(fb_320x240, 320, 240, 176, 5, ktag, MAIX_COL_YELLOW, 1);

    /* Waterfall frame */
    maix_draw_rect(fb_320x240, 320, 240, 45, 21, SONIC_WF_W + 2, SONIC_WF_H + 2, MAIX_RGB565(30, 64, 96), 1);

    /* Middle area: TX 24x24 (x=48, y=77) + telemetry + RX 24x24 (x=200, y=77) */
    maix_draw_string(fb_320x240, 320, 240, 48, 65,
                     img_mode ? (src_idx == 0 ? "TX:CAM" : "TX:ART") : "TX:TXT",
                     MAIX_COL_CYAN, 1);
    draw_img24_box(fb_320x240, 48, 77, 3, &tx_snap, 0x0FU,
                   img_mode ? MAIX_COL_CYAN : MAIX_RGB565(45, 70, 95));

    /* Center telemetry column (x=126..196) */
    char t1[16], t2[16], t3[16], t4[16];
    if (pk_hz > 0) snprintf(t1, sizeof(t1), "%dHz", pk_hz);
    else snprintf(t1, sizeof(t1), "IDLE");
    int got_chunks = 0;
    for (int b = 0; b < 4; b++) if (chunk_mask & (1U << b)) got_chunks++;
    snprintf(t2, sizeof(t2), "SSTV %d/4", has_rx_img ? (chunk_mask ? got_chunks : 4) : 0);
    snprintf(t3, sizeof(t3), "OK:%lu", (unsigned long)ok_cnt);
    snprintf(t4, sizeof(t4), wav_dur > 0.05f ? "W:%.1fs" : "NO WAV", (double)wav_dur);

    maix_draw_string(fb_320x240, 320, 240, 126, 80,  t1, pk_hz > 0 ? MAIX_COL_GREEN : MAIX_RGB565(130, 150, 175), 1);
    maix_draw_string(fb_320x240, 320, 240, 126, 98,  t2, MAIX_COL_MAGENTA, 1);
    maix_draw_string(fb_320x240, 320, 240, 126, 116, t3, bad_cnt ? MAIX_COL_YELLOW : MAIX_COL_GREEN, 1);
    maix_draw_string(fb_320x240, 320, 240, 126, 134, t4, MAIX_COL_CYAN, 1);

    maix_draw_string(fb_320x240, 320, 240, 200, 65, "RX:SSTV", MAIX_COL_GREEN, 1);
    draw_img24_box(fb_320x240, 200, 77, 3, &rx_snap,
                   has_rx_img ? (chunk_mask ? chunk_mask : 0x0FU) : 0x00U,
                   has_rx_img ? MAIX_COL_GREEN : MAIX_RGB565(45, 70, 95));

    /* Bottom info card (y=154..213) */
    maix_draw_filled_rect(fb_320x240, 320, 240, 44, 154, 232, 58, MAIX_RGB565(11, 20, 36));
    maix_draw_rect(fb_320x240, 320, 240, 44, 154, 232, 58, MAIX_RGB565(30, 58, 92), 1);

    char l_tx[36], l_rx[36], l_st[36];
    if (img_mode) {
        static const char *const k_in[5] = {"LIVE OV2710 CAM", "ART: PADLOCK", "ART: HEART", "ART: SMILEY", "ART: RADAR"};
        snprintf(l_tx, sizeof(l_tx), "TX: %.22s", k_in[src_idx % 5]);
    } else {
        snprintf(l_tx, sizeof(l_tx), "TX: %.22s", tx_m);
    }
    snprintf(l_rx, sizeof(l_rx), "RX: %.22s", rx_m);
    snprintf(l_st, sizeof(l_st), "%.26s", st_m);

    maix_draw_string(fb_320x240, 320, 240, 49, 160, l_tx, MAIX_COL_YELLOW, 1);
    maix_draw_string(fb_320x240, 320, 240, 49, 176, l_rx, MAIX_COL_GREEN, 1);
    maix_draw_string(fb_320x240, 320, 240, 49, 194, l_st, MAIX_COL_CYAN, 1);

    if (hud_out && hud_cap > 0) {
        snprintf(hud_out, hud_cap, "ENC=WAV B1=Mode B2=Test B3=Key");
    }
}

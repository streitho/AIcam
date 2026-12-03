#include "maix_vec3d.h"
#include "maix_camera.h"
#include "maix_cv.h"
#include "maix_hw.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/esp32_p4_eye.h"
#include "cJSON.h"
#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "maix_vec3d";

/* Internal working resolution: 160x120 (Level 0) and 80x60 (Level 1 pyramid) */
#define W0  160
#define H0  120
#define W1   80
#define H1   60

#define GRID_COLS 8
#define GRID_ROWS 6

typedef struct {
    uint8_t *y_curr;    /* W0*H0 */
    uint8_t *y_prev;    /* W0*H0 */
    uint8_t *cr_curr;   /* W0*H0 */
    uint8_t *cb_curr;   /* W0*H0 */
    uint8_t *pyr_curr;  /* W1*H1 */
    uint8_t *pyr_prev;  /* W1*H1 */
    int16_t *lap_buf;   /* W0*H0 2nd derivative */
    uint8_t *edge_map;  /* W0*H0 1 = 2nd-deriv zero-crossing line */
} vec3d_work_t;

static vec3d_work_t s_wk = {0};
static SemaphoreHandle_t s_lock = NULL;
static bool s_inited = false;
static bool s_have_prev = false;

static maix_vec3d_node_t s_nodes[MAIX_VEC3D_MAX_NODES];
static maix_vec3d_edge_t s_edges[MAIX_VEC3D_MAX_EDGES];
static int s_node_cnt = 0;
static int s_edge_cnt = 0;
static uint16_t s_next_id = 1;
static int s_target_nodes = 48;
static uint32_t s_save_idx = 0;

static maix_vec3d_status_t s_st = {
    .mode = MAIX_VEC3D_MODE_SCAN,
    .visual_gyro = true,
    .view_dist = 2.6f,
    .imu_name = "VisualGyro",
};

/* Optional external I2C IMU support (MPU6050 0x68/0x69 or QMI8658 0x6B/0x6A) */
typedef enum {
    IMU_NONE = 0,
    IMU_MPU6050,
    IMU_QMI8658,
} hw_imu_type_t;

static hw_imu_type_t s_imu_type = IMU_NONE;
static i2c_master_dev_handle_t s_imu_dev = NULL;
static int64_t s_imu_last_us = 0;

static inline int clamp_i(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float clamp_f(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* --- Optional External I2C IMU Probe & Read --- */

static esp_err_t imu_read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(dev, &reg, 1, out, len, 20);
}

static esp_err_t imu_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    return i2c_master_transmit(dev, b, 2, 20);
}

static void probe_external_imu(void)
{
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (!bus) return;

    /* 1. Try MPU6050 / MPU6500 / ICM20689 at 0x68, 0x69 (WHO_AM_I @ 0x75) */
    const uint8_t mpu_addrs[2] = {0x68, 0x69};
    for (int i = 0; i < 2; i++) {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = mpu_addrs[i],
            .scl_speed_hz = 400000,
        };
        i2c_master_dev_handle_t dev = NULL;
        if (i2c_master_bus_add_device(bus, &cfg, &dev) == ESP_OK) {
            uint8_t who = 0;
            if (imu_read_regs(dev, 0x75, &who, 1) == ESP_OK &&
                (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x98)) {
                imu_write_reg(dev, 0x6B, 0x00); /* Wake up */
                imu_write_reg(dev, 0x1B, 0x08); /* +/-500 dps */
                s_imu_dev = dev;
                s_imu_type = IMU_MPU6050;
                s_st.has_hw_imu = true;
                snprintf(s_st.imu_name, sizeof(s_st.imu_name), "MPU6050(0x%02X)", mpu_addrs[i]);
                ESP_LOGI(TAG, "Detected external I2C IMU: %s", s_st.imu_name);
                return;
            }
            i2c_master_bus_rm_device(dev);
        }
    }

    /* 2. Try QMI8658 at 0x6B, 0x6A (WHO_AM_I @ 0x00 == 0x05) */
    const uint8_t qmi_addrs[2] = {0x6B, 0x6A};
    for (int i = 0; i < 2; i++) {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = qmi_addrs[i],
            .scl_speed_hz = 400000,
        };
        i2c_master_dev_handle_t dev = NULL;
        if (i2c_master_bus_add_device(bus, &cfg, &dev) == ESP_OK) {
            uint8_t who = 0;
            if (imu_read_regs(dev, 0x00, &who, 1) == ESP_OK && who == 0x05) {
                imu_write_reg(dev, 0x02, 0x60); /* CTRL1: auto-inc */
                imu_write_reg(dev, 0x04, 0x54); /* CTRL3: gyro 512dps */
                imu_write_reg(dev, 0x08, 0x03); /* CTRL7: enable accel+gyro */
                s_imu_dev = dev;
                s_imu_type = IMU_QMI8658;
                s_st.has_hw_imu = true;
                snprintf(s_st.imu_name, sizeof(s_st.imu_name), "QMI8658(0x%02X)", qmi_addrs[i]);
                ESP_LOGI(TAG, "Detected external I2C IMU: %s", s_st.imu_name);
                return;
            }
            i2c_master_bus_rm_device(dev);
        }
    }
}

static bool poll_hw_imu_delta(float *dyaw_deg, float *dpitch_deg, float *droll_deg)
{
    if (s_imu_type == IMU_NONE || !s_imu_dev) return false;
    int64_t now = esp_timer_get_time();
    float dt = (s_imu_last_us > 0) ? (float)(now - s_imu_last_us) * 1e-6f : 0.03f;
    s_imu_last_us = now;
    if (dt > 0.25f) dt = 0.03f;

    uint8_t raw[6] = {0};
    float gx = 0, gy = 0, gz = 0;
    if (s_imu_type == IMU_MPU6050) {
        if (imu_read_regs(s_imu_dev, 0x43, raw, 6) != ESP_OK) return false;
        int16_t rx = (int16_t)((raw[0] << 8) | raw[1]);
        int16_t ry = (int16_t)((raw[2] << 8) | raw[3]);
        int16_t rz = (int16_t)((raw[4] << 8) | raw[5]);
        gx = (float)rx / 65.5f;
        gy = (float)ry / 65.5f;
        gz = (float)rz / 65.5f;
    } else if (s_imu_type == IMU_QMI8658) {
        if (imu_read_regs(s_imu_dev, 0x3B, raw, 6) != ESP_OK) return false;
        int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
        int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
        int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);
        gx = (float)rx / 64.0f;
        gy = (float)ry / 64.0f;
        gz = (float)rz / 64.0f;
    }
    if (fabsf(gx) < 1.5f) gx = 0;
    if (fabsf(gy) < 1.5f) gy = 0;
    if (fabsf(gz) < 1.5f) gz = 0;

    *dpitch_deg = gx * dt;
    *dyaw_deg   = gy * dt;
    *droll_deg  = gz * dt;
    return true;
}

/* --- Stage 1: Downsample RGB565 -> 160x120 Y/Cr/Cb + 80x60 Pyramid + 2nd Derivative LoG --- */

static void extract_planes_and_pyramid(const uint16_t *fb320)
{
    for (int y = 0; y < H0; y++) {
        const uint16_t *r0 = fb320 + (size_t)(y * 2) * MAIX_CAM_W;
        const uint16_t *r1 = r0 + MAIX_CAM_W;
        uint8_t *dy  = s_wk.y_curr  + y * W0;
        uint8_t *dcr = s_wk.cr_curr + y * W0;
        uint8_t *dcb = s_wk.cb_curr + y * W0;
        for (int x = 0; x < W0; x++) {
            uint16_t p0 = r0[x * 2];
            uint16_t p1 = r0[x * 2 + 1];
            uint16_t p2 = r1[x * 2];
            uint16_t p3 = r1[x * 2 + 1];
            int r = (((p0 >> 8) & 0xF8) + ((p1 >> 8) & 0xF8) + ((p2 >> 8) & 0xF8) + ((p3 >> 8) & 0xF8)) >> 2;
            int g = (((p0 >> 3) & 0xFC) + ((p1 >> 3) & 0xFC) + ((p2 >> 3) & 0xFC) + ((p3 >> 3) & 0xFC)) >> 2;
            int b = (((p0 << 3) & 0xF8) + ((p1 << 3) & 0xF8) + ((p2 << 3) & 0xF8) + ((p3 << 3) & 0xF8)) >> 2;
            int yv  = (77 * r + 150 * g + 29 * b) >> 8;
            int crv = clamp_i(128 + ((128 * r - 107 * g - 21 * b) >> 8), 0, 255);
            int cbv = clamp_i(128 + ((-43 * r - 85 * g + 128 * b) >> 8), 0, 255);
            dy[x]  = (uint8_t)yv;
            dcr[x] = (uint8_t)crv;
            dcb[x] = (uint8_t)cbv;
        }
    }

    /* Level 1 pyramid (80x60) for coarse KLT tracking */
    for (int y = 0; y < H1; y++) {
        const uint8_t *r0 = s_wk.y_curr + (y * 2) * W0;
        const uint8_t *r1 = r0 + W0;
        uint8_t *dst = s_wk.pyr_curr + y * W1;
        for (int x = 0; x < W1; x++) {
            dst[x] = (uint8_t)((r0[x * 2] + r0[x * 2 + 1] + r1[x * 2] + r1[x * 2 + 1] + 2) >> 2);
        }
    }
}

static void compute_2nd_deriv_edges(void)
{
    memset(s_wk.lap_buf, 0, W0 * H0 * sizeof(int16_t));
    memset(s_wk.edge_map, 0, W0 * H0);

    /* Multi-channel discrete 2nd derivative (Laplacian) across Y, Cr, Cb.
     * Takes the signed channel with largest absolute curvature so both light
     * and pure color transitions generate crisp 2nd-derivative lines. */
    for (int y = 1; y < H0 - 1; y++) {
        int row = y * W0;
        for (int x = 1; x < W0 - 1; x++) {
            int i = row + x;
            int ly  = (int)s_wk.y_curr[i - 1]  + (int)s_wk.y_curr[i + 1]
                    + (int)s_wk.y_curr[i - W0] + (int)s_wk.y_curr[i + W0] - 4 * (int)s_wk.y_curr[i];
            int lcr = ((int)s_wk.cr_curr[i - 1]  + (int)s_wk.cr_curr[i + 1]
                     + (int)s_wk.cr_curr[i - W0] + (int)s_wk.cr_curr[i + W0] - 4 * (int)s_wk.cr_curr[i]) * 2;
            int lcb = ((int)s_wk.cb_curr[i - 1]  + (int)s_wk.cb_curr[i + 1]
                     + (int)s_wk.cb_curr[i - W0] + (int)s_wk.cb_curr[i + W0] - 4 * (int)s_wk.cb_curr[i]) * 2;

            int best = ly;
            if (abs(lcr) > abs(best)) best = lcr;
            if (abs(lcb) > abs(best)) best = lcb;
            s_wk.lap_buf[i] = (int16_t)best;
        }
    }

    /* Marr-Hildreth zero-crossing detector: line sits where 2nd derivative flips sign with strong slope */
    const int zc_thresh = 28;
    for (int y = 2; y < H0 - 2; y++) {
        int row = y * W0;
        for (int x = 2; x < W0 - 2; x++) {
            int i = row + x;
            int16_t c = s_wk.lap_buf[i];
            int16_t r = s_wk.lap_buf[i + 1];
            int16_t d = s_wk.lap_buf[i + W0];
            bool zc = false;
            if (((c > 0 && r < 0) || (c < 0 && r > 0)) && abs((int)c - (int)r) >= zc_thresh) zc = true;
            else if (((c > 0 && d < 0) || (c < 0 && d > 0)) && abs((int)c - (int)d) >= zc_thresh) zc = true;
            else if (abs((int)c) >= zc_thresh * 2) zc = true;
            if (zc) s_wk.edge_map[i] = 1;
        }
    }
}

/* --- Stage 2: Select Top-N Crossing Nodes (Hessian/Shi-Tomasi Corner Score on 2nd-Deriv Lines) --- */

static float node_crossing_score(int x, int y)
{
    /* Compute 2x2 structure tensor over 5x5 window centered on a 2nd-deriv edge pixel.
     * High min-eigenvalue / Harris determinant identifies where 2nd-deriv lines cross! */
    int32_t sxx = 0, syy = 0, sxy = 0;
    int edge_nb = 0;
    for (int dy = -2; dy <= 2; dy++) {
        int r = (y + dy) * W0;
        for (int dx = -2; dx <= 2; dx++) {
            int idx = r + (x + dx);
            if (s_wk.edge_map[idx]) edge_nb++;
            int gx = (int)s_wk.y_curr[idx + 1] - (int)s_wk.y_curr[idx - 1];
            int gy = (int)s_wk.y_curr[idx + W0] - (int)s_wk.y_curr[idx - W0];
            sxx += gx * gx;
            syy += gy * gy;
            sxy += gx * gy;
        }
    }
    if (edge_nb < 3) return 0.0f;
    float det = (float)sxx * (float)syy - (float)sxy * (float)sxy;
    float tr  = (float)(sxx + syy);
    float harris = det - 0.05f * tr * tr;
    return (harris > 0.0f) ? harris * (float)edge_nb : 0.0f;
}

static void sample_node_color(const uint16_t *fb320, float u, float v, uint8_t *r, uint8_t *g, uint8_t *b)
{
    int ix = clamp_i((int)lrintf(u), 0, MAIX_CAM_W - 1);
    int iy = clamp_i((int)lrintf(v), 0, MAIX_CAM_H - 1);
    uint16_t p = fb320[iy * MAIX_CAM_W + ix];
    *r = (uint8_t)((p >> 8) & 0xF8);
    *g = (uint8_t)((p >> 3) & 0xFC);
    *b = (uint8_t)((p << 3) & 0xF8);
}

static void seed_top_n_crossing_nodes(const uint16_t *fb320)
{
    int target = clamp_i(s_target_nodes, 16, MAIX_VEC3D_MAX_NODES);
    if (s_node_cnt >= target) return;

    /* Spatial grid bucketing (8x6) so features spread cleanly across the entire view */
    const int cw = W0 / GRID_COLS;
    const int ch = H0 / GRID_ROWS;
    typedef struct { int x, y; float score; } cand_t;
    cand_t best_cell[GRID_COLS * GRID_ROWS];
    int cand_cnt = 0;

    for (int gy = 0; gy < GRID_ROWS; gy++) {
        for (int gx = 0; gx < GRID_COLS; gx++) {
            int x0 = gx * cw + 4;
            int y0 = gy * ch + 4;
            int x1 = (gx + 1) * cw - 4;
            int y1 = (gy + 1) * ch - 4;
            if (x0 < 6) x0 = 6;
            if (y0 < 6) y0 = 6;
            if (x1 > W0 - 6) x1 = W0 - 6;
            if (y1 > H0 - 6) y1 = H0 - 6;

            float bscore = 80000.0f;
            int bx = -1, by = -1;
            for (int y = y0; y < y1; y += 2) {
                for (int x = x0; x < x1; x += 2) {
                    if (!s_wk.edge_map[y * W0 + x]) continue;
                    float sc = node_crossing_score(x, y);
                    if (sc > bscore) {
                        bscore = sc;
                        bx = x;
                        by = y;
                    }
                }
            }
            if (bx >= 0) {
                best_cell[cand_cnt++] = (cand_t){bx, by, bscore};
            }
        }
    }

    /* Sort candidates descending by crossing score */
    for (int i = 0; i < cand_cnt - 1; i++) {
        for (int j = i + 1; j < cand_cnt; j++) {
            if (best_cell[j].score > best_cell[i].score) {
                cand_t tmp = best_cell[i];
                best_cell[i] = best_cell[j];
                best_cell[j] = tmp;
            }
        }
    }

    const float min_dist2 = 16.0f * 16.0f; /* Min 16px separation in 320x240 coords */
    for (int c = 0; c < cand_cnt && s_node_cnt < target; c++) {
        float nu = (float)(best_cell[c].x * 2);
        float nv = (float)(best_cell[c].y * 2);
        bool too_close = false;
        for (int i = 0; i < s_node_cnt; i++) {
            float dx = s_nodes[i].u - nu;
            float dy = s_nodes[i].v - nv;
            if (dx * dx + dy * dy < min_dist2) {
                too_close = true;
                break;
            }
        }
        if (too_close) continue;

        maix_vec3d_node_t *nd = &s_nodes[s_node_cnt++];
        memset(nd, 0, sizeof(*nd));
        nd->active = true;
        nd->id = s_next_id++;
        nd->u = nu;
        nd->v = nv;
        nd->z = 1.25f;
        nd->x = (nu - 160.0f) / 160.0f * nd->z;
        nd->y = -(nv - 120.0f) / 160.0f * nd->z;
        nd->depth_conf = 0.0f;
        nd->track_age = 0;
        sample_node_color(fb320, nu, nv, &nd->r, &nd->g, &nd->b);
    }
}

/* --- Stage 3: Straight Vector Graph Extraction (Bresenham Edge-Verified k-NN Graph) --- */

static uint8_t measure_edge_support(int x0, int y0, int x1, int y1)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int total = 0, hits = 0;

    while (1) {
        if (x0 >= 1 && x0 < W0 - 1 && y0 >= 1 && y0 < H0 - 1) {
            total++;
            /* Check 3x3 tolerance band around the straight line on 2nd-deriv edge map */
            int idx = y0 * W0 + x0;
            if (s_wk.edge_map[idx] || s_wk.edge_map[idx - 1] || s_wk.edge_map[idx + 1] ||
                s_wk.edge_map[idx - W0] || s_wk.edge_map[idx + W0]) {
                hits++;
            }
        }
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
    return total > 0 ? (uint8_t)((hits * 100) / total) : 0;
}

static void build_vector_edges(void)
{
    s_edge_cnt = 0;
    const float max_len2 = 92.0f * 92.0f; /* Max straight vector length in 320x240 space */

    for (int i = 0; i < s_node_cnt; i++) {
        int nb_idx[5] = {-1, -1, -1, -1, -1};
        float nb_d2[5] = {1e9f, 1e9f, 1e9f, 1e9f, 1e9f};

        for (int j = 0; j < s_node_cnt; j++) {
            if (i == j) continue;
            float dx = s_nodes[j].u - s_nodes[i].u;
            float dy = s_nodes[j].v - s_nodes[i].v;
            float d2 = dx * dx + dy * dy;
            if (d2 > max_len2 || d2 < 25.0f) continue;

            for (int k = 0; k < 5; k++) {
                if (d2 < nb_d2[k]) {
                    for (int m = 4; m > k; m--) {
                        nb_d2[m] = nb_d2[m - 1];
                        nb_idx[m] = nb_idx[m - 1];
                    }
                    nb_d2[k] = d2;
                    nb_idx[k] = j;
                    break;
                }
            }
        }

        int added_for_i = 0;
        for (int k = 0; k < 5 && s_edge_cnt < MAIX_VEC3D_MAX_EDGES; k++) {
            int j = nb_idx[k];
            if (j < 0) continue;
            int a = i < j ? i : j;
            int b = i < j ? j : i;

            bool dup = false;
            for (int e = 0; e < s_edge_cnt; e++) {
                if (s_edges[e].a == a && s_edges[e].b == b) { dup = true; break; }
            }
            if (dup) continue;

            uint8_t sup = measure_edge_support((int)(s_nodes[a].u * 0.5f), (int)(s_nodes[a].v * 0.5f),
                                               (int)(s_nodes[b].u * 0.5f), (int)(s_nodes[b].v * 0.5f));
            /* Keep vectors with strong 2nd-derivative edge support, or closest neighbor backbone */
            if (sup >= 42 || (k == 0 && added_for_i == 0 && nb_d2[k] < 60.0f * 60.0f)) {
                s_edges[s_edge_cnt++] = (maix_vec3d_edge_t){(uint16_t)a, (uint16_t)b, sup};
                added_for_i++;
            }
        }
    }
}

/* --- Stage 4: 2-Level Pyramidal Lucas-Kanade (KLT) Optical Flow + Forward-Backward Check --- */

static float sample_bilinear(const uint8_t *img, int w, int h, float x, float y)
{
    int x0 = (int)floorf(x);
    int y0 = (int)floorf(y);
    if (x0 < 0 || y0 < 0 || x0 >= w - 1 || y0 >= h - 1) return -1.0f;
    float fx = x - (float)x0;
    float fy = y - (float)y0;
    const uint8_t *r0 = img + y0 * w + x0;
    const uint8_t *r1 = r0 + w;
    float top = r0[0] * (1.0f - fx) + r0[1] * fx;
    float bot = r1[0] * (1.0f - fx) + r1[1] * fx;
    return top * (1.0f - fy) + bot * fy;
}

static bool klt_track_level(const uint8_t *prev, const uint8_t *curr, int w, int h,
                            float px, float py, float *cx, float *cy, int win_r, int iters)
{
    if (px < win_r + 2 || py < win_r + 2 || px >= w - win_r - 2 || py >= h - win_r - 2) return false;

    float gxx = 0, gyy = 0, gxy = 0;
    float patch[(2 * 3 + 1) * (2 * 3 + 1)];
    float gx_arr[(2 * 3 + 1) * (2 * 3 + 1)];
    float gy_arr[(2 * 3 + 1) * (2 * 3 + 1)];
    int idx = 0;

    for (int dy = -win_r; dy <= win_r; dy++) {
        for (int dx = -win_r; dx <= win_r; dx++) {
            float v  = sample_bilinear(prev, w, h, px + dx, py + dy);
            float vr = sample_bilinear(prev, w, h, px + dx + 1.0f, py + dy);
            float vl = sample_bilinear(prev, w, h, px + dx - 1.0f, py + dy);
            float vd = sample_bilinear(prev, w, h, px + dx, py + dy + 1.0f);
            float vu = sample_bilinear(prev, w, h, px + dx, py + dy - 1.0f);
            if (v < 0 || vr < 0 || vl < 0 || vd < 0 || vu < 0) return false;
            float gx = 0.5f * (vr - vl);
            float gy = 0.5f * (vd - vu);
            patch[idx] = v;
            gx_arr[idx] = gx;
            gy_arr[idx] = gy;
            gxx += gx * gx;
            gyy += gy * gy;
            gxy += gx * gy;
            idx++;
        }
    }

    float det = gxx * gyy - gxy * gxy;
    if (det < 120.0f) return false;
    float inv_det = 1.0f / det;

    float tx = *cx;
    float ty = *cy;
    for (int it = 0; it < iters; it++) {
        if (tx < win_r + 1 || ty < win_r + 1 || tx >= w - win_r - 1 || ty >= h - win_r - 1) return false;
        float bx = 0, by = 0;
        int k = 0;
        for (int dy = -win_r; dy <= win_r; dy++) {
            for (int dx = -win_r; dx <= win_r; dx++) {
                float cv = sample_bilinear(curr, w, h, tx + dx, ty + dy);
                if (cv < 0) return false;
                float diff = patch[k] - cv;
                bx += diff * gx_arr[k];
                by += diff * gy_arr[k];
                k++;
            }
        }
        float step_x = ( gyy * bx - gxy * by) * inv_det;
        float step_y = (-gxy * bx + gxx * by) * inv_det;
        tx += step_x;
        ty += step_y;
        if (step_x * step_x + step_y * step_y < 0.01f) break;
    }

    *cx = tx;
    *cy = ty;
    return true;
}

static bool klt_track_point_pyramidal(float px0, float py0, float *cx0, float *cy0)
{
    /* Coarse level (80x60) */
    float p1x = px0 * 0.5f, p1y = py0 * 0.5f;
    float c1x = p1x, c1y = p1y;
    if (!klt_track_level(s_wk.pyr_prev, s_wk.pyr_curr, W1, H1, p1x, p1y, &c1x, &c1y, 3, 4)) {
        return false;
    }

    /* Fine level (160x120) forward */
    float fx = c1x * 2.0f, fy = c1y * 2.0f;
    if (!klt_track_level(s_wk.y_prev, s_wk.y_curr, W0, H0, px0, py0, &fx, &fy, 3, 4)) {
        return false;
    }

    /* Forward-backward consistency check */
    float bx = px0, by = py0;
    if (!klt_track_level(s_wk.y_curr, s_wk.y_prev, W0, H0, fx, fy, &bx, &by, 3, 3)) {
        return false;
    }
    float fb_err2 = (bx - px0) * (bx - px0) + (by - py0) * (by - py0);
    if (fb_err2 > 2.25f) return false; /* > 1.5 px FB error */

    *cx0 = fx;
    *cy0 = fy;
    return true;
}

/* Estimate global visual gyro flow (used to orbit 3D view when no HW IMU is attached) */
static void estimate_global_visual_flow(float *out_dx, float *out_dy)
{
    static const int pts_x[9] = {30, 80, 130, 30, 80, 130, 30, 80, 130};
    static const int pts_y[9] = {25, 25,  25, 60, 60,  60, 95, 95,  95};
    float sx = 0, sy = 0;
    int ok = 0;
    for (int i = 0; i < 9; i++) {
        float cx = 0, cy = 0;
        if (klt_track_point_pyramidal((float)pts_x[i], (float)pts_y[i], &cx, &cy)) {
            sx += (cx - (float)pts_x[i]);
            sy += (cy - (float)pts_y[i]);
            ok++;
        }
    }
    if (ok >= 3) {
        *out_dx = sx / (float)ok;
        *out_dy = sy / (float)ok;
    } else {
        *out_dx = 0.0f;
        *out_dy = 0.0f;
    }
}

/* --- Stage 5: 3D Depth from Relative Node Movement Speed (Motion Parallax + Kalman Fusion) --- */

static int float_cmp(const void *a, const void *b)
{
    float fa = *(const float *)a;
    float fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

static void track_nodes_and_update_3d(const uint16_t *fb320)
{
    float speeds[MAIX_VEC3D_MAX_NODES];
    int spd_cnt = 0;
    int kept = 0;

    for (int i = 0; i < s_node_cnt; i++) {
        float px = s_nodes[i].u * 0.5f;
        float py = s_nodes[i].v * 0.5f;
        float cx = px, cy = py;

        if (klt_track_point_pyramidal(px, py, &cx, &cy)) {
            float nu = cx * 2.0f;
            float nv = cy * 2.0f;
            float vx = nu - s_nodes[i].u;
            float vy = nv - s_nodes[i].v;
            float sp = sqrtf(vx * vx + vy * vy);
            if (sp < 42.0f && nu >= 8.0f && nu < MAIX_CAM_W - 8.0f && nv >= 8.0f && nv < MAIX_CAM_H - 8.0f) {
                if (kept != i) s_nodes[kept] = s_nodes[i];
                s_nodes[kept].u = nu;
                s_nodes[kept].v = nv;
                s_nodes[kept].vx = vx;
                s_nodes[kept].vy = vy;
                s_nodes[kept].track_age++;
                speeds[spd_cnt++] = sp;
                kept++;
            }
        }
    }
    s_node_cnt = kept;
    s_st.tracked_count = kept;

    /* Compute median node speed (scene motion baseline) */
    float med_sp = 0.0f;
    if (spd_cnt >= 4) {
        qsort(speeds, (size_t)spd_cnt, sizeof(float), float_cmp);
        med_sp = speeds[spd_cnt / 2];
    }
    s_st.mean_flow = med_sp;

    /* Update 3D depth via relative parallax speed when camera translates cleanly */
    int ready_3d = 0;
    for (int i = 0; i < s_node_cnt; i++) {
        maix_vec3d_node_t *nd = &s_nodes[i];
        if (med_sp >= 0.75f && nd->track_age >= 2) {
            float sp = sqrtf(nd->vx * nd->vx + nd->vy * nd->vy);
            /* Faster-moving node = closer (smaller Z); slower-moving node = farther (larger Z) */
            float rel = (sp + 0.35f) / (med_sp + 0.35f);
            float z_meas = clamp_f(1.25f / rel, 0.35f, 2.80f);
            float alpha = clamp_f(0.18f * (1.0f - 0.65f * nd->depth_conf), 0.05f, 0.25f);
            nd->z = nd->z * (1.0f - alpha) + z_meas * alpha;
            nd->depth_conf = clamp_f(nd->depth_conf + 0.06f * fminf(med_sp, 4.0f) * 0.5f, 0.0f, 1.0f);
        }
        /* Re-project back to metric-normalized 3D camera frame */
        nd->x = ((nd->u - 160.0f) / 145.0f) * nd->z;
        nd->y = -((nd->v - 120.0f) / 145.0f) * nd->z;
        if (nd->depth_conf >= 0.20f) ready_3d++;
    }

    s_st.depth_ready_pct = (s_node_cnt > 0) ? (100.0f * (float)ready_3d / (float)s_node_cnt) : 0.0f;

    /* Re-seed new 2nd-derivative crossing nodes into vacated areas */
    if (s_node_cnt < s_target_nodes - 4) {
        seed_top_n_crossing_nodes(fb320);
    }
    build_vector_edges();
}

/* --- Stage 6: On-Device 240x240 2D Overlay & 3D Wireframe Renderer --- */

static uint16_t depth_to_color565(float z, float conf)
{
    if (conf < 0.15f) return MAIX_COL_CYAN;
    /* Near (0.4) -> bright gold/orange; Mid (1.25) -> neon cyan; Far (2.6) -> deep blue */
    float t = clamp_f((z - 0.45f) / 1.85f, 0.0f, 1.0f);
    int r, g, b;
    if (t < 0.5f) {
        float u = t * 2.0f;
        r = (int)(255 * (1.0f - u) + 30 * u);
        g = (int)(175 * (1.0f - u) + 245 * u);
        b = (int)(30  * (1.0f - u) + 235 * u);
    } else {
        float u = (t - 0.5f) * 2.0f;
        r = (int)(30  * (1.0f - u) + 85 * u);
        g = (int)(245 * (1.0f - u) + 85 * u);
        b = (int)(235 * (1.0f - u) + 255 * u);
    }
    return MAIX_RGB565(r, g, b);
}

static void render_scan_overlay(uint16_t *fb)
{
    if (s_st.wireframe_only) {
        maix_draw_filled_rect(fb, MAIX_CAM_W, MAIX_CAM_H, 0, 0, MAIX_CAM_W, MAIX_CAM_H, MAIX_RGB565(6, 10, 22));
        /* Draw faint 2nd-derivative edge pixels in dark teal */
        for (int y = 0; y < H0; y++) {
            for (int x = 0; x < W0; x++) {
                if (s_wk.edge_map[y * W0 + x]) {
                    maix_draw_pixel(fb, MAIX_CAM_W, MAIX_CAM_H, x * 2, y * 2, MAIX_RGB565(18, 65, 85));
                }
            }
        }
    }

    /* Draw extracted straight vector edges */
    for (int e = 0; e < s_edge_cnt; e++) {
        const maix_vec3d_node_t *na = &s_nodes[s_edges[e].a];
        const maix_vec3d_node_t *nb = &s_nodes[s_edges[e].b];
        uint16_t col = depth_to_color565(0.5f * (na->z + nb->z), 0.5f * (na->depth_conf + nb->depth_conf));
        maix_draw_line(fb, MAIX_CAM_W, MAIX_CAM_H, (int)na->u, (int)na->v, (int)nb->u, (int)nb->v, col, 1);
    }

    /* Draw tracked crossing nodes + motion vectors */
    for (int i = 0; i < s_node_cnt; i++) {
        const maix_vec3d_node_t *nd = &s_nodes[i];
        uint16_t col = depth_to_color565(nd->z, nd->depth_conf);
        maix_draw_circle(fb, MAIX_CAM_W, MAIX_CAM_H, (int)nd->u, (int)nd->v, 2, col, -1);
        if (fabsf(nd->vx) + fabsf(nd->vy) > 1.2f) {
            maix_draw_line(fb, MAIX_CAM_W, MAIX_CAM_H,
                           (int)nd->u, (int)nd->v,
                           (int)(nd->u - nd->vx * 2.0f), (int)(nd->v - nd->vy * 2.0f),
                           MAIX_COL_YELLOW, 1);
        }
    }
}

static bool project_3d(float x, float y, float z, float cx_c, float cy_c, float cz_c,
                       float cyaw, float syaw, float cpitch, float spitch, float croll, float sroll,
                       float dist, int *out_sx, int *out_sy, float *out_rz)
{
    /* Center around model centroid */
    float px = x - cx_c;
    float py = y - cy_c;
    float pz = z - cz_c;

    /* Yaw around Y */
    float x1 = px * cyaw + pz * syaw;
    float z1 = -px * syaw + pz * cyaw;
    float y1 = py;

    /* Pitch around X */
    float y2 = y1 * cpitch - z1 * spitch;
    float z2 = y1 * spitch + z1 * cpitch;
    float x2 = x1;

    /* Roll around Z */
    float x3 = x2 * croll - y2 * sroll;
    float y3 = x2 * sroll + y2 * croll;
    float z3 = z2 + dist;

    if (z3 < 0.25f) return false;
    float f = 210.0f / z3;
    *out_sx = (int)(160.0f + x3 * f);
    *out_sy = (int)(116.0f - y3 * f);
    *out_rz = z3;
    return true;
}

static void render_3d_model_view(uint16_t *fb)
{
    maix_draw_filled_rect(fb, MAIX_CAM_W, MAIX_CAM_H, 0, 0, MAIX_CAM_W, MAIX_CAM_H, MAIX_RGB565(6, 10, 22));

    float yaw_r   = s_st.yaw   * 0.01745329f;
    float pitch_r = s_st.pitch * 0.01745329f;
    float roll_r  = s_st.roll  * 0.01745329f;
    float cyaw = cosf(yaw_r), syaw = sinf(yaw_r);
    float cpitch = cosf(pitch_r), spitch = sinf(pitch_r);
    float croll = cosf(roll_r), sroll = sinf(roll_r);

    /* Compute 3D centroid */
    float cx_c = 0, cy_c = 0, cz_c = 1.25f;
    if (s_node_cnt > 0) {
        cz_c = 0;
        for (int i = 0; i < s_node_cnt; i++) {
            cx_c += s_nodes[i].x;
            cy_c += s_nodes[i].y;
            cz_c += s_nodes[i].z;
        }
        cx_c /= (float)s_node_cnt;
        cy_c /= (float)s_node_cnt;
        cz_c /= (float)s_node_cnt;
    }

    /* Draw subtle 3D reference floor grid */
    const uint16_t grid_col = MAIX_RGB565(22, 34, 56);
    for (int g = -3; g <= 3; g++) {
        float gf = (float)g * 0.45f;
        int x0, y0, x1, y1;
        float rz0, rz1;
        if (project_3d(cx_c + gf, cy_c - 0.85f, cz_c - 1.35f, cx_c, cy_c, cz_c,
                       cyaw, syaw, cpitch, spitch, croll, sroll, s_st.view_dist, &x0, &y0, &rz0) &&
            project_3d(cx_c + gf, cy_c - 0.85f, cz_c + 1.35f, cx_c, cy_c, cz_c,
                       cyaw, syaw, cpitch, spitch, croll, sroll, s_st.view_dist, &x1, &y1, &rz1)) {
            maix_draw_line(fb, MAIX_CAM_W, MAIX_CAM_H, x0, y0, x1, y1, grid_col, 1);
        }
        if (project_3d(cx_c - 1.35f, cy_c - 0.85f, cz_c + gf, cx_c, cy_c, cz_c,
                       cyaw, syaw, cpitch, spitch, croll, sroll, s_st.view_dist, &x0, &y0, &rz0) &&
            project_3d(cx_c + 1.35f, cy_c - 0.85f, cz_c + gf, cx_c, cy_c, cz_c,
                       cyaw, syaw, cpitch, spitch, croll, sroll, s_st.view_dist, &x1, &y1, &rz1)) {
            maix_draw_line(fb, MAIX_CAM_W, MAIX_CAM_H, x0, y0, x1, y1, grid_col, 1);
        }
    }

    /* Project all 3D nodes */
    int sx[MAIX_VEC3D_MAX_NODES];
    int sy[MAIX_VEC3D_MAX_NODES];
    float rz[MAIX_VEC3D_MAX_NODES];
    bool vis[MAIX_VEC3D_MAX_NODES];
    for (int i = 0; i < s_node_cnt; i++) {
        vis[i] = project_3d(s_nodes[i].x, s_nodes[i].y, s_nodes[i].z, cx_c, cy_c, cz_c,
                            cyaw, syaw, cpitch, spitch, croll, sroll, s_st.view_dist,
                            &sx[i], &sy[i], &rz[i]);
    }

    /* Draw 3D wireframe vectors */
    for (int e = 0; e < s_edge_cnt; e++) {
        int a = s_edges[e].a;
        int b = s_edges[e].b;
        if (!vis[a] || !vis[b]) continue;
        float zm = 0.5f * (s_nodes[a].z + s_nodes[b].z);
        uint16_t col = depth_to_color565(zm, 1.0f);
        maix_draw_line(fb, MAIX_CAM_W, MAIX_CAM_H, sx[a], sy[a], sx[b], sy[b], col, 1);
    }

    /* Draw 3D vertices */
    for (int i = 0; i < s_node_cnt; i++) {
        if (!vis[i]) continue;
        uint16_t col = depth_to_color565(s_nodes[i].z, 1.0f);
        int rad = rz[i] < 2.2f ? 3 : 2;
        maix_draw_circle(fb, MAIX_CAM_W, MAIX_CAM_H, sx[i], sy[i], rad, col, -1);
    }

    /* Top mini header inside 240x240 visible area (x: 40..280) */
    char hdr[48];
    snprintf(hdr, sizeof(hdr), "3D VIEW %s Y:%.0f P:%.0f",
             s_st.has_hw_imu ? "IMU" : (s_st.visual_gyro ? "VGYRO" : "MAN"),
             s_st.yaw, s_st.pitch);
    maix_draw_string(fb, MAIX_CAM_W, MAIX_CAM_H, 46, 6, hdr, MAIX_COL_CYAN, 1);
}

/* --- Public API --- */

esp_err_t maix_vec3d_init(void)
{
    if (s_inited) return ESP_OK;
    s_lock = xSemaphoreCreateMutex();
    s_wk.y_curr   = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.y_prev   = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.cr_curr  = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.cb_curr  = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.pyr_curr = (uint8_t *)heap_caps_calloc(W1 * H1, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.pyr_prev = (uint8_t *)heap_caps_calloc(W1 * H1, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.lap_buf  = (int16_t *)heap_caps_calloc(W0 * H0, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.edge_map = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!s_wk.y_curr || !s_wk.y_prev || !s_wk.cr_curr || !s_wk.cb_curr ||
        !s_wk.pyr_curr || !s_wk.pyr_prev || !s_wk.lap_buf || !s_wk.edge_map) {
        ESP_LOGE(TAG, "Failed to allocate Vec3D PSRAM buffers");
        return ESP_ERR_NO_MEM;
    }

    probe_external_imu();
    s_inited = true;
    ESP_LOGI(TAG, "3D Vector SfM initialized (IMU=%s)", s_st.imu_name);
    return ESP_OK;
}

void maix_vec3d_reset(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_node_cnt = 0;
    s_edge_cnt = 0;
    s_have_prev = false;
    s_st.node_count = 0;
    s_st.edge_count = 0;
    s_st.tracked_count = 0;
    s_st.depth_ready_pct = 0.0f;
    xSemaphoreGive(s_lock);
}

void maix_vec3d_process_and_render(uint16_t *fb_320x240)
{
    if (!fb_320x240) return;
    if (!s_inited && maix_vec3d_init() != ESP_OK) return;

    xSemaphoreTake(s_lock, portMAX_DELAY);

    /* Swap previous pyramid & luma planes */
    uint8_t *tmp = s_wk.y_prev;   s_wk.y_prev = s_wk.y_curr;     s_wk.y_curr = tmp;
    tmp = s_wk.pyr_prev;          s_wk.pyr_prev = s_wk.pyr_curr; s_wk.pyr_curr = tmp;

    extract_planes_and_pyramid(fb_320x240);

    if (s_st.mode == MAIX_VEC3D_MODE_SCAN) {
        compute_2nd_deriv_edges();
        if (!s_have_prev || s_node_cnt == 0) {
            seed_top_n_crossing_nodes(fb_320x240);
            build_vector_edges();
        } else {
            track_nodes_and_update_3d(fb_320x240);
        }
        s_have_prev = true;
        s_st.node_count = s_node_cnt;
        s_st.edge_count = s_edge_cnt;
        render_scan_overlay(fb_320x240);
    } else {
        /* 3D VIEW mode: update perspective from HW I2C IMU or Visual Optical-Flow Gyro */
        float dy = 0, dp = 0, dr = 0;
        if (s_st.has_hw_imu && poll_hw_imu_delta(&dy, &dp, &dr)) {
            s_st.yaw   += dy;
            s_st.pitch = clamp_f(s_st.pitch + dp, -80.0f, 80.0f);
            s_st.roll  = clamp_f(s_st.roll  + dr, -45.0f, 45.0f);
        } else if (s_st.visual_gyro && s_have_prev) {
            float gdx = 0, gdy = 0;
            estimate_global_visual_flow(&gdx, &gdy);
            if (fabsf(gdx) > 0.35f) s_st.yaw += gdx * 1.4f;
            if (fabsf(gdy) > 0.35f) s_st.pitch = clamp_f(s_st.pitch + gdy * 1.1f, -75.0f, 75.0f);
        }
        s_have_prev = true;
        render_3d_model_view(fb_320x240);
    }

    xSemaphoreGive(s_lock);
}

void maix_vec3d_set_mode(maix_vec3d_mode_t mode)
{
    if (!s_lock) { s_st.mode = mode; return; }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.mode = mode;
    if (mode == MAIX_VEC3D_MODE_VIEW) {
        s_imu_last_us = esp_timer_get_time();
    }
    xSemaphoreGive(s_lock);
}

maix_vec3d_mode_t maix_vec3d_get_mode(void) { return s_st.mode; }

void maix_vec3d_set_target_nodes(int n)
{
    s_target_nodes = clamp_i(n, 16, MAIX_VEC3D_MAX_NODES);
}

int maix_vec3d_get_target_nodes(void) { return s_target_nodes; }
void maix_vec3d_set_wireframe_only(bool on) { s_st.wireframe_only = on; }
bool maix_vec3d_get_wireframe_only(void) { return s_st.wireframe_only; }
void maix_vec3d_set_visual_gyro(bool on) { s_st.visual_gyro = on; }
bool maix_vec3d_get_visual_gyro(void) { return s_st.visual_gyro; }

void maix_vec3d_orbit_delta(float dyaw_deg, float dpitch_deg)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.yaw += dyaw_deg;
    if (s_st.yaw >= 360.0f) s_st.yaw -= 360.0f;
    if (s_st.yaw < 0.0f) s_st.yaw += 360.0f;
    s_st.pitch = clamp_f(s_st.pitch + dpitch_deg, -80.0f, 80.0f);
    xSemaphoreGive(s_lock);
}

void maix_vec3d_reset_view(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.yaw = 0.0f;
    s_st.pitch = 0.0f;
    s_st.roll = 0.0f;
    s_st.view_dist = 2.6f;
    xSemaphoreGive(s_lock);
}

void maix_vec3d_get_status(maix_vec3d_status_t *out)
{
    if (!out) return;
    if (!s_lock) { *out = s_st; return; }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_st;
    xSemaphoreGive(s_lock);
}

/* --- Stage 7: Three.js BufferGeometry JSON & Self-Contained glTF 2.0 Export --- */

static char *base64_encode(const uint8_t *in, size_t len)
{
    static const char tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t out_len = 4 * ((len + 2) / 3);
    char *out = (char *)heap_caps_malloc(out_len + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!out) return NULL;
    size_t oi = 0;
    for (size_t i = 0; i < len; i += 3) {
        uint32_t v = ((uint32_t)in[i]) << 16;
        if (i + 1 < len) v |= ((uint32_t)in[i + 1]) << 8;
        if (i + 2 < len) v |= (uint32_t)in[i + 2];
        out[oi++] = tbl[(v >> 18) & 0x3F];
        out[oi++] = tbl[(v >> 12) & 0x3F];
        out[oi++] = (i + 1 < len) ? tbl[(v >> 6) & 0x3F] : '=';
        out[oi++] = (i + 2 < len) ? tbl[v & 0x3F] : '=';
    }
    out[oi] = '\0';
    return out;
}

char *maix_vec3d_export_threejs_json(void)
{
    maix_vec3d_node_t nodes[MAIX_VEC3D_MAX_NODES];
    maix_vec3d_edge_t edges[MAIX_VEC3D_MAX_EDGES];
    int nc = 0, ec = 0;

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        nc = s_node_cnt;
        ec = s_edge_cnt;
        if (nc > 0) memcpy(nodes, s_nodes, (size_t)nc * sizeof(nodes[0]));
        if (ec > 0) memcpy(edges, s_edges, (size_t)ec * sizeof(edges[0]));
        xSemaphoreGive(s_lock);
    }

    /* Standard Three.js BufferGeometry JSON (loads via THREE.BufferGeometryLoader
     * into THREE.LineSegments) + raw nodes/edges arrays for inspection */
    cJSON *root = cJSON_CreateObject();
    cJSON *meta = cJSON_AddObjectToObject(root, "metadata");
    cJSON_AddNumberToObject(meta, "version", 4.6);
    cJSON_AddStringToObject(meta, "type", "BufferGeometry");
    cJSON_AddStringToObject(meta, "generator", "ESP32-P4-EYE MaixOS Vec3D SfM");

    cJSON *data = cJSON_AddObjectToObject(root, "data");
    cJSON *attrs = cJSON_AddObjectToObject(data, "attributes");

    cJSON *pos = cJSON_AddObjectToObject(attrs, "position");
    cJSON_AddNumberToObject(pos, "itemSize", 3);
    cJSON_AddStringToObject(pos, "type", "Float32Array");
    cJSON *pos_arr = cJSON_AddArrayToObject(pos, "array");

    cJSON *col = cJSON_AddObjectToObject(attrs, "color");
    cJSON_AddNumberToObject(col, "itemSize", 3);
    cJSON_AddStringToObject(col, "type", "Float32Array");
    cJSON *col_arr = cJSON_AddArrayToObject(col, "array");

    /* Emit line-segment pairs (a -> b) so THREE.LineSegments renders directly */
    for (int e = 0; e < ec; e++) {
        const maix_vec3d_node_t *a = &nodes[edges[e].a];
        const maix_vec3d_node_t *b = &nodes[edges[e].b];
        cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(a->x));
        cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(a->y));
        cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(-a->z));
        cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(b->x));
        cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(b->y));
        cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(-b->z));

        cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(a->r / 255.0));
        cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(a->g / 255.0));
        cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(a->b / 255.0));
        cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(b->r / 255.0));
        cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(b->g / 255.0));
        cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(b->b / 255.0));
    }

    /* Also include compact graph arrays for lightweight web preview */
    cJSON *narr = cJSON_AddArrayToObject(root, "nodes");
    for (int i = 0; i < nc; i++) {
        cJSON *n = cJSON_CreateArray();
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].x));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].y));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(-nodes[i].z));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].r));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].g));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].b));
        cJSON_AddItemToArray(narr, n);
    }
    cJSON *earr = cJSON_AddArrayToObject(root, "edges");
    for (int e = 0; e < ec; e++) {
        cJSON *ed = cJSON_CreateArray();
        cJSON_AddItemToArray(ed, cJSON_CreateNumber(edges[e].a));
        cJSON_AddItemToArray(ed, cJSON_CreateNumber(edges[e].b));
        cJSON_AddItemToArray(earr, ed);
    }

    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return txt;
}

char *maix_vec3d_export_gltf_json(void)
{
    maix_vec3d_node_t nodes[MAIX_VEC3D_MAX_NODES];
    maix_vec3d_edge_t edges[MAIX_VEC3D_MAX_EDGES];
    int nc = 0, ec = 0;

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        nc = s_node_cnt;
        ec = s_edge_cnt;
        if (nc > 0) memcpy(nodes, s_nodes, (size_t)nc * sizeof(nodes[0]));
        if (ec > 0) memcpy(edges, s_edges, (size_t)ec * sizeof(edges[0]));
        xSemaphoreGive(s_lock);
    }
    if (nc == 0) {
        /* Emit single origin node so glTF is always schema-valid */
        memset(&nodes[0], 0, sizeof(nodes[0]));
        nc = 1;
    }

    /* Pack binary buffer: float32 POSITION[nc*3] + float32 COLOR_0[nc*3] + uint16 INDICES[ec*2] */
    size_t pos_bytes = (size_t)nc * 3 * sizeof(float);
    size_t col_bytes = (size_t)nc * 3 * sizeof(float);
    size_t idx_bytes = (size_t)(ec > 0 ? ec * 2 : 2) * sizeof(uint16_t);
    size_t tot_bytes = pos_bytes + col_bytes + idx_bytes;

    uint8_t *bin = (uint8_t *)heap_caps_calloc(1, tot_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!bin) return NULL;

    float *pbuf = (float *)bin;
    float *cbuf = (float *)(bin + pos_bytes);
    uint16_t *ibuf = (uint16_t *)(bin + pos_bytes + col_bytes);

    float minp[3] = {1e9f, 1e9f, 1e9f};
    float maxp[3] = {-1e9f, -1e9f, -1e9f};
    for (int i = 0; i < nc; i++) {
        float px = nodes[i].x, py = nodes[i].y, pz = -nodes[i].z;
        pbuf[i * 3 + 0] = px; pbuf[i * 3 + 1] = py; pbuf[i * 3 + 2] = pz;
        if (px < minp[0]) minp[0] = px;
        if (px > maxp[0]) maxp[0] = px;
        if (py < minp[1]) minp[1] = py;
        if (py > maxp[1]) maxp[1] = py;
        if (pz < minp[2]) minp[2] = pz;
        if (pz > maxp[2]) maxp[2] = pz;
        cbuf[i * 3 + 0] = nodes[i].r / 255.0f;
        cbuf[i * 3 + 1] = nodes[i].g / 255.0f;
        cbuf[i * 3 + 2] = nodes[i].b / 255.0f;
    }
    int idx_cnt = ec > 0 ? ec * 2 : 2;
    if (ec > 0) {
        for (int e = 0; e < ec; e++) {
            ibuf[e * 2 + 0] = edges[e].a;
            ibuf[e * 2 + 1] = edges[e].b;
        }
    }

    char *b64 = base64_encode(bin, tot_bytes);
    free(bin);
    if (!b64) return NULL;

    size_t uri_len = strlen(b64) + 40;
    char *uri = (char *)heap_caps_malloc(uri_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!uri) { free(b64); return NULL; }
    snprintf(uri, uri_len, "data:application/octet-stream;base64,%s", b64);
    free(b64);

    cJSON *root = cJSON_CreateObject();
    cJSON *asset = cJSON_AddObjectToObject(root, "asset");
    cJSON_AddStringToObject(asset, "version", "2.0");
    cJSON_AddStringToObject(asset, "generator", "ESP32-P4-EYE MaixOS Vec3D");
    cJSON_AddNumberToObject(root, "scene", 0);

    cJSON *scenes = cJSON_AddArrayToObject(root, "scenes");
    cJSON *sc = cJSON_CreateObject();
    cJSON *sn = cJSON_AddArrayToObject(sc, "nodes");
    cJSON_AddItemToArray(sn, cJSON_CreateNumber(0));
    cJSON_AddItemToArray(scenes, sc);

    cJSON *gnodes = cJSON_AddArrayToObject(root, "nodes");
    cJSON *gn = cJSON_CreateObject();
    cJSON_AddNumberToObject(gn, "mesh", 0);
    cJSON_AddStringToObject(gn, "name", "Vec3D_Wireframe");
    cJSON_AddItemToArray(gnodes, gn);

    cJSON *meshes = cJSON_AddArrayToObject(root, "meshes");
    cJSON *mesh = cJSON_CreateObject();
    cJSON *prims = cJSON_AddArrayToObject(mesh, "primitives");
    cJSON *pr = cJSON_CreateObject();
    cJSON *pa = cJSON_AddObjectToObject(pr, "attributes");
    cJSON_AddNumberToObject(pa, "POSITION", 0);
    cJSON_AddNumberToObject(pa, "COLOR_0", 1);
    cJSON_AddNumberToObject(pr, "indices", 2);
    cJSON_AddNumberToObject(pr, "mode", 1); /* 1 = GL_LINES */
    cJSON_AddItemToArray(prims, pr);
    cJSON_AddItemToArray(meshes, mesh);

    cJSON *bufs = cJSON_AddArrayToObject(root, "buffers");
    cJSON *bf = cJSON_CreateObject();
    cJSON_AddStringToObject(bf, "uri", uri);
    cJSON_AddNumberToObject(bf, "byteLength", (double)tot_bytes);
    cJSON_AddItemToArray(bufs, bf);
    free(uri);

    cJSON *bvs = cJSON_AddArrayToObject(root, "bufferViews");
    cJSON *bv0 = cJSON_CreateObject();
    cJSON_AddNumberToObject(bv0, "buffer", 0); cJSON_AddNumberToObject(bv0, "byteOffset", 0);
    cJSON_AddNumberToObject(bv0, "byteLength", (double)pos_bytes); cJSON_AddNumberToObject(bv0, "target", 34962);
    cJSON_AddItemToArray(bvs, bv0);

    cJSON *bv1 = cJSON_CreateObject();
    cJSON_AddNumberToObject(bv1, "buffer", 0); cJSON_AddNumberToObject(bv1, "byteOffset", (double)pos_bytes);
    cJSON_AddNumberToObject(bv1, "byteLength", (double)col_bytes); cJSON_AddNumberToObject(bv1, "target", 34962);
    cJSON_AddItemToArray(bvs, bv1);

    cJSON *bv2 = cJSON_CreateObject();
    cJSON_AddNumberToObject(bv2, "buffer", 0); cJSON_AddNumberToObject(bv2, "byteOffset", (double)(pos_bytes + col_bytes));
    cJSON_AddNumberToObject(bv2, "byteLength", (double)idx_bytes); cJSON_AddNumberToObject(bv2, "target", 34963);
    cJSON_AddItemToArray(bvs, bv2);

    cJSON *accs = cJSON_AddArrayToObject(root, "accessors");
    cJSON *ac0 = cJSON_CreateObject();
    cJSON_AddNumberToObject(ac0, "bufferView", 0); cJSON_AddNumberToObject(ac0, "componentType", 5126);
    cJSON_AddNumberToObject(ac0, "count", nc); cJSON_AddStringToObject(ac0, "type", "VEC3");
    cJSON *mn = cJSON_AddArrayToObject(ac0, "min");
    cJSON *mx = cJSON_AddArrayToObject(ac0, "max");
    for (int k = 0; k < 3; k++) {
        cJSON_AddItemToArray(mn, cJSON_CreateNumber(minp[k]));
        cJSON_AddItemToArray(mx, cJSON_CreateNumber(maxp[k]));
    }
    cJSON_AddItemToArray(accs, ac0);

    cJSON *ac1 = cJSON_CreateObject();
    cJSON_AddNumberToObject(ac1, "bufferView", 1); cJSON_AddNumberToObject(ac1, "componentType", 5126);
    cJSON_AddNumberToObject(ac1, "count", nc); cJSON_AddStringToObject(ac1, "type", "VEC3");
    cJSON_AddItemToArray(accs, ac1);

    cJSON *ac2 = cJSON_CreateObject();
    cJSON_AddNumberToObject(ac2, "bufferView", 2); cJSON_AddNumberToObject(ac2, "componentType", 5123);
    cJSON_AddNumberToObject(ac2, "count", idx_cnt); cJSON_AddStringToObject(ac2, "type", "SCALAR");
    cJSON_AddItemToArray(accs, ac2);

    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return txt;
}

esp_err_t maix_vec3d_save_files(char *out_path, size_t out_path_cap)
{
    s_save_idx++;
    char p_three[96], p_gltf[96];
    if (maix_hw_sd_mounted()) {
        snprintf(p_three, sizeof(p_three), "%s/models/vec3d_%04lu.three.json", MAIX_SD_ROOT, (unsigned long)s_save_idx);
        snprintf(p_gltf,  sizeof(p_gltf),  "%s/models/vec3d_%04lu.gltf",       MAIX_SD_ROOT, (unsigned long)s_save_idx);
    } else {
        snprintf(p_three, sizeof(p_three), "%s/vec3d_%04lu.three.json", MAIX_SPIFFS_ROOT, (unsigned long)s_save_idx);
        snprintf(p_gltf,  sizeof(p_gltf),  "%s/vec3d_%04lu.gltf",       MAIX_SPIFFS_ROOT, (unsigned long)s_save_idx);
    }

    char *jthree = maix_vec3d_export_threejs_json();
    char *jgltf  = maix_vec3d_export_gltf_json();
    bool ok = false;

    if (jthree) {
        FILE *f = fopen(p_three, "wb");
        if (f) {
            fwrite(jthree, 1, strlen(jthree), f);
            fclose(f);
            ok = true;
        }
        free(jthree);
    }
    if (jgltf) {
        FILE *f = fopen(p_gltf, "wb");
        if (f) {
            fwrite(jgltf, 1, strlen(jgltf), f);
            fclose(f);
            ok = true;
        }
        free(jgltf);
    }

    if (ok) {
        strlcpy(s_st.last_saved, p_gltf, sizeof(s_st.last_saved));
        if (out_path && out_path_cap > 0) strlcpy(out_path, p_gltf, out_path_cap);
        ESP_LOGI(TAG, "Saved 3D vector model: %s & %s", p_three, p_gltf);
        return ESP_OK;
    }
    return ESP_FAIL;
}

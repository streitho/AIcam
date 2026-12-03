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

#define GRID_COLS 32
#define GRID_ROWS 24
#define HASH_COLS 16
#define HASH_ROWS 12

typedef struct {
    int16_t x, y;
    float score;
} vec3d_cand_t;

typedef struct {
    uint8_t *y_curr;    /* W0*H0 */
    uint8_t *y_prev;    /* W0*H0 */
    uint8_t *cr_curr;   /* W0*H0 */
    uint8_t *cb_curr;   /* W0*H0 */
    uint8_t *pyr_curr;  /* W1*H1 */
    uint8_t *pyr_prev;  /* W1*H1 */
    int16_t *lap_buf;   /* W0*H0 2nd derivative */
    uint8_t *edge_map;  /* W0*H0 1 = 2nd-deriv zero-crossing line */
    uint8_t *xor_a;     /* W0*H0 double-XOR scratch pass 1 */
    uint8_t *xor_b;     /* W0*H0 double-XOR scratch pass 2 (combined Y/Cr/Cb) */
    uint8_t *xor_y;     /* W0*H0 double-XOR Y plane for feature detection */
    uint8_t *xor_cr;    /* W0*H0 double-XOR Cr plane */
    uint8_t *xor_cb;    /* W0*H0 double-XOR Cb plane */
    /* PSRAM scratch buffers for up to 1024 nodes + 1024 textured triangles */
    maix_vec3d_node_t *nodes;
    maix_vec3d_edge_t *edges;
    maix_vec3d_tri_t  *tris;
    vec3d_cand_t *cands;    /* up to 2048 candidates */
    float *speeds;          /* MAX_NODES */
    int *proj_sx;           /* MAX_NODES */
    int *proj_sy;           /* MAX_NODES */
    float *proj_rz;         /* MAX_NODES */
    uint8_t *proj_vis;      /* MAX_NODES */
    int16_t *hash_head;     /* HASH_COLS*HASH_ROWS */
    int16_t *hash_next;     /* MAX_NODES */
    /* Cut-out triangle texture atlas (320x240) + 8-neighbor Gaussian filter + Z-buffer */
    uint16_t *tex_raw;      /* 320*240 raw cutout inside triangles */
    uint16_t *tex_rgb565;   /* 320*240 8-neighbor Gaussian-filtered triangle texture */
    uint8_t  *tex_mask;     /* 320*240 1 = inside a triangle cutout */
    uint16_t *zbuf;         /* 320*240 depth buffer for textured 3D rendering */
} vec3d_work_t;

static vec3d_work_t s_wk = {0};
static SemaphoreHandle_t s_lock = NULL;
static bool s_inited = false;
static bool s_have_prev = false;

static int s_node_cnt = 0;
static int s_edge_cnt = 0;
static int s_tri_cnt = 0;
static bool s_tex_dirty = true;
static uint32_t s_scan_frame_cnt = 0;
static uint16_t s_next_id = 1;
static const int k_node_steps[] = {16, 24, 32, 48, 64, 96, 128, 192, 256, 384, 512, 768, 1024};
static const int k_node_step_count = (int)(sizeof(k_node_steps) / sizeof(k_node_steps[0]));
static int s_target_step_idx = 3; /* Default -> 48 nodes */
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

/* Double neighbor-XOR pre-filter: XOR every pixel with its 4 neighbors across
 * the whole image (Pass 1), and then apply neighbor-XOR a second time (Pass 2). */
static void neighbor_xor_pass(const uint8_t *src, uint8_t *dst)
{
    memset(dst, 0, W0 * H0);
    for (int y = 1; y < H0 - 1; y++) {
        int row = y * W0;
        for (int x = 1; x < W0 - 1; x++) {
            int i = row + x;
            uint8_t c = src[i];
            int acc = (c ^ src[i - 1]) + (c ^ src[i + 1]) +
                      (c ^ src[i - W0]) + (c ^ src[i + W0]);
            dst[i] = (uint8_t)(acc >> 2);
        }
    }
}

static void apply_double_neighbor_xor_planes(void)
{
    /* Pass 1 -> Pass 2 on Y, Cr, Cb before feature detection */
    neighbor_xor_pass(s_wk.y_curr,  s_wk.xor_a);
    neighbor_xor_pass(s_wk.xor_a,   s_wk.xor_y);

    neighbor_xor_pass(s_wk.cr_curr, s_wk.xor_a);
    neighbor_xor_pass(s_wk.xor_a,   s_wk.xor_cr);

    neighbor_xor_pass(s_wk.cb_curr, s_wk.xor_a);
    neighbor_xor_pass(s_wk.xor_a,   s_wk.xor_cb);

    /* Combined max-channel double-XOR map for corner/crossing scoring */
    for (int i = 0; i < W0 * H0; i++) {
        uint8_t m = s_wk.xor_y[i];
        if (s_wk.xor_cr[i] > m) m = s_wk.xor_cr[i];
        if (s_wk.xor_cb[i] > m) m = s_wk.xor_cb[i];
        s_wk.xor_b[i] = m;
    }
}

static void compute_2nd_deriv_edges(void)
{
    /* Step 1: Double neighbor-XOR across the whole image before feature detection */
    apply_double_neighbor_xor_planes();

    memset(s_wk.lap_buf, 0, W0 * H0 * sizeof(int16_t));
    memset(s_wk.edge_map, 0, W0 * H0);

    /* Multi-channel discrete 2nd derivative (Laplacian) on the double-XOR planes */
    for (int y = 1; y < H0 - 1; y++) {
        int row = y * W0;
        for (int x = 1; x < W0 - 1; x++) {
            int i = row + x;
            int ly  = (int)s_wk.xor_y[i - 1]  + (int)s_wk.xor_y[i + 1]
                    + (int)s_wk.xor_y[i - W0] + (int)s_wk.xor_y[i + W0] - 4 * (int)s_wk.xor_y[i];
            int lcr = ((int)s_wk.xor_cr[i - 1]  + (int)s_wk.xor_cr[i + 1]
                     + (int)s_wk.xor_cr[i - W0] + (int)s_wk.xor_cr[i + W0] - 4 * (int)s_wk.xor_cr[i]) * 2;
            int lcb = ((int)s_wk.xor_cb[i - 1]  + (int)s_wk.xor_cb[i + 1]
                     + (int)s_wk.xor_cb[i - W0] + (int)s_wk.xor_cb[i + W0] - 4 * (int)s_wk.xor_cb[i]) * 2;

            int best = ly;
            if (abs(lcr) > abs(best)) best = lcr;
            if (abs(lcb) > abs(best)) best = lcb;
            s_wk.lap_buf[i] = (int16_t)best;
        }
    }

    /* Marr-Hildreth zero-crossing detector on double-XOR 2nd derivative */
    const int zc_thresh = 24;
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
    /* Compute 2x2 structure tensor over 5x5 window on double-XOR edge response.
     * High Harris determinant identifies where double-XOR 2nd-deriv lines cross! */
    int32_t sxx = 0, syy = 0, sxy = 0;
    int edge_nb = 0;
    for (int dy = -2; dy <= 2; dy++) {
        int r = (y + dy) * W0;
        for (int dx = -2; dx <= 2; dx++) {
            int idx = r + (x + dx);
            if (s_wk.edge_map[idx]) edge_nb++;
            int gx = (int)s_wk.xor_b[idx + 1] - (int)s_wk.xor_b[idx - 1];
            int gy = (int)s_wk.xor_b[idx + W0] - (int)s_wk.xor_b[idx - W0];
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

static int cand_cmp_desc(const void *a, const void *b)
{
    float sa = ((const vec3d_cand_t *)a)->score;
    float sb = ((const vec3d_cand_t *)b)->score;
    return (sb > sa) - (sb < sa);
}

static void seed_top_n_crossing_nodes(const uint16_t *fb320)
{
    int target = clamp_i(s_target_nodes, 16, MAIX_VEC3D_MAX_NODES);
    if (s_node_cnt >= target || !s_wk.nodes || !s_wk.cands) return;

    /* High-resolution 32x24 spatial grid (768 cells, up to 2 peaks/cell -> supports N=1024 cleanly) */
    const int cw = W0 / GRID_COLS; /* 5 px */
    const int ch = H0 / GRID_ROWS; /* 5 px */
    const int max_cands = 2048;
    int cand_cnt = 0;
    const float score_floor = (target > 256) ? 18000.0f : ((target > 96) ? 40000.0f : 80000.0f);
    const int stride = (target > 256) ? 1 : 2;

    for (int gy = 0; gy < GRID_ROWS && cand_cnt < max_cands; gy++) {
        int y0 = gy * ch;
        int y1 = (gy + 1) * ch;
        if (y0 < 4) y0 = 4;
        if (y1 > H0 - 4) y1 = H0 - 4;

        for (int gx = 0; gx < GRID_COLS && cand_cnt < max_cands; gx++) {
            int x0 = gx * cw;
            int x1 = (gx + 1) * cw;
            if (x0 < 4) x0 = 4;
            if (x1 > W0 - 4) x1 = W0 - 4;

            float b1 = score_floor, b2 = score_floor;
            int bx1 = -1, by1 = -1, bx2 = -1, by2 = -1;

            for (int y = y0; y < y1; y += stride) {
                for (int x = x0; x < x1; x += stride) {
                    if (!s_wk.edge_map[y * W0 + x]) continue;
                    float sc = node_crossing_score(x, y);
                    if (sc > b1) {
                        b2 = b1; bx2 = bx1; by2 = by1;
                        b1 = sc; bx1 = x;   by1 = y;
                    } else if (target > 512 && sc > b2 && (abs(x - bx1) + abs(y - by1)) >= 2) {
                        b2 = sc; bx2 = x; by2 = y;
                    }
                }
            }
            if (bx1 >= 0 && cand_cnt < max_cands) {
                s_wk.cands[cand_cnt++] = (vec3d_cand_t){(int16_t)bx1, (int16_t)by1, b1};
            }
            if (bx2 >= 0 && cand_cnt < max_cands) {
                s_wk.cands[cand_cnt++] = (vec3d_cand_t){(int16_t)bx2, (int16_t)by2, b2};
            }
        }
    }

    if (cand_cnt > 1) {
        qsort(s_wk.cands, (size_t)cand_cnt, sizeof(vec3d_cand_t), cand_cmp_desc);
    }

    /* Adaptive minimum spacing so N=16..64 spreads wide while N=512..1024 packs richly */
    float min_sep = (target > 512) ? 4.5f : ((target > 256) ? 6.5f : ((target > 96) ? 10.0f : 16.0f));
    float min_dist2 = min_sep * min_sep;

    /* Populate spatial hash with existing nodes for O(1) spacing checks */
    memset(s_wk.hash_head, -1, HASH_COLS * HASH_ROWS * sizeof(int16_t));
    for (int i = 0; i < s_node_cnt; i++) {
        int hx = clamp_i((int)(s_wk.nodes[i].u * HASH_COLS / MAIX_CAM_W), 0, HASH_COLS - 1);
        int hy = clamp_i((int)(s_wk.nodes[i].v * HASH_ROWS / MAIX_CAM_H), 0, HASH_ROWS - 1);
        int cell = hy * HASH_COLS + hx;
        s_wk.hash_next[i] = s_wk.hash_head[cell];
        s_wk.hash_head[cell] = (int16_t)i;
    }

    for (int c = 0; c < cand_cnt && s_node_cnt < target; c++) {
        float nu = (float)(s_wk.cands[c].x * 2);
        float nv = (float)(s_wk.cands[c].y * 2);
        int hx = clamp_i((int)(nu * HASH_COLS / MAIX_CAM_W), 0, HASH_COLS - 1);
        int hy = clamp_i((int)(nv * HASH_ROWS / MAIX_CAM_H), 0, HASH_ROWS - 1);

        bool too_close = false;
        for (int dy = -1; dy <= 1 && !too_close; dy++) {
            int ny = hy + dy;
            if (ny < 0 || ny >= HASH_ROWS) continue;
            for (int dx = -1; dx <= 1 && !too_close; dx++) {
                int nx = hx + dx;
                if (nx < 0 || nx >= HASH_COLS) continue;
                for (int16_t idx = s_wk.hash_head[ny * HASH_COLS + nx]; idx >= 0; idx = s_wk.hash_next[idx]) {
                    float ddx = s_wk.nodes[idx].u - nu;
                    float ddy = s_wk.nodes[idx].v - nv;
                    if (ddx * ddx + ddy * ddy < min_dist2) {
                        too_close = true;
                        break;
                    }
                }
            }
        }
        if (too_close) continue;

        int ni = s_node_cnt++;
        maix_vec3d_node_t *nd = &s_wk.nodes[ni];
        memset(nd, 0, sizeof(*nd));
        nd->active = true;
        nd->id = s_next_id++;
        nd->u = nu;
        nd->v = nv;
        nd->tu = nu;
        nd->tv = nv;
        nd->z = 1.25f;
        nd->x = (nu - 160.0f) / 145.0f * nd->z;
        nd->y = -(nv - 120.0f) / 145.0f * nd->z;
        nd->depth_conf = 0.0f;
        nd->track_age = 0;
        sample_node_color(fb320, nu, nv, &nd->r, &nd->g, &nd->b);

        int cell = hy * HASH_COLS + hx;
        s_wk.hash_next[ni] = s_wk.hash_head[cell];
        s_wk.hash_head[cell] = (int16_t)ni;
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
    if (s_node_cnt < 2 || !s_wk.nodes || !s_wk.edges) return;

    /* Spatial hash (16x12) for fast O(N) neighbor graph construction up to N=1024 */
    memset(s_wk.hash_head, -1, HASH_COLS * HASH_ROWS * sizeof(int16_t));
    for (int i = 0; i < s_node_cnt; i++) {
        int hx = clamp_i((int)(s_wk.nodes[i].u * HASH_COLS / MAIX_CAM_W), 0, HASH_COLS - 1);
        int hy = clamp_i((int)(s_wk.nodes[i].v * HASH_ROWS / MAIX_CAM_H), 0, HASH_ROWS - 1);
        int cell = hy * HASH_COLS + hx;
        s_wk.hash_next[i] = s_wk.hash_head[cell];
        s_wk.hash_head[cell] = (int16_t)i;
    }

    const int max_nb = (s_node_cnt > 256) ? 3 : 4;
    const float max_len = (s_node_cnt > 512) ? 28.0f : ((s_node_cnt > 256) ? 40.0f : ((s_node_cnt > 96) ? 62.0f : 92.0f));
    const float max_len2 = max_len * max_len;
    const int search_r = (s_node_cnt > 256) ? 1 : 2;

    for (int i = 0; i < s_node_cnt && s_edge_cnt < MAIX_VEC3D_MAX_EDGES; i++) {
        int nb_idx[4] = {-1, -1, -1, -1};
        float nb_d2[4] = {1e9f, 1e9f, 1e9f, 1e9f};
        int hx = clamp_i((int)(s_wk.nodes[i].u * HASH_COLS / MAIX_CAM_W), 0, HASH_COLS - 1);
        int hy = clamp_i((int)(s_wk.nodes[i].v * HASH_ROWS / MAIX_CAM_H), 0, HASH_ROWS - 1);

        for (int dy = -search_r; dy <= search_r; dy++) {
            int ny = hy + dy;
            if (ny < 0 || ny >= HASH_ROWS) continue;
            for (int dx = -search_r; dx <= search_r; dx++) {
                int nx = hx + dx;
                if (nx < 0 || nx >= HASH_COLS) continue;
                for (int16_t j = s_wk.hash_head[ny * HASH_COLS + nx]; j >= 0; j = s_wk.hash_next[j]) {
                    /* Only consider j > i so every undirected pair is visited once (zero duplicate scan!) */
                    if (j <= i) continue;
                    float ddx = s_wk.nodes[j].u - s_wk.nodes[i].u;
                    float ddy = s_wk.nodes[j].v - s_wk.nodes[i].v;
                    float d2 = ddx * ddx + ddy * ddy;
                    if (d2 > max_len2 || d2 < 16.0f) continue;

                    for (int k = 0; k < max_nb; k++) {
                        if (d2 < nb_d2[k]) {
                            for (int m = max_nb - 1; m > k; m--) {
                                nb_d2[m] = nb_d2[m - 1];
                                nb_idx[m] = nb_idx[m - 1];
                            }
                            nb_d2[k] = d2;
                            nb_idx[k] = j;
                            break;
                        }
                    }
                }
            }
        }

        int added_for_i = 0;
        for (int k = 0; k < max_nb && s_edge_cnt < MAIX_VEC3D_MAX_EDGES; k++) {
            int j = nb_idx[k];
            if (j < 0) continue;
            uint8_t sup = measure_edge_support((int)(s_wk.nodes[i].u * 0.5f), (int)(s_wk.nodes[i].v * 0.5f),
                                               (int)(s_wk.nodes[j].u * 0.5f), (int)(s_wk.nodes[j].v * 0.5f));
            if (sup >= 42 || (k == 0 && added_for_i == 0 && nb_d2[k] < (max_len * 0.65f) * (max_len * 0.65f))) {
                s_wk.edges[s_edge_cnt++] = (maix_vec3d_edge_t){(uint16_t)i, (uint16_t)j, sup};
                added_for_i++;
            }
        }
    }
}

/* --- Stage 3b: Extract Triangles from Vector Graph + Cut-Out & 8-Neighbor Gaussian Texture Bake --- */

static void build_vector_triangles(void)
{
    s_tri_cnt = 0;
    if (s_node_cnt < 3 || s_edge_cnt < 2 || !s_wk.nodes || !s_wk.edges || !s_wk.tris) return;

    /* Compact per-node adjacency list (up to 6 neighbors/node) from s_wk.edges */
    static uint16_t adj[MAIX_VEC3D_MAX_NODES][6];
    static uint8_t  adj_n[MAIX_VEC3D_MAX_NODES];
    memset(adj_n, 0, (size_t)s_node_cnt);

    for (int e = 0; e < s_edge_cnt; e++) {
        uint16_t a = s_wk.edges[e].a;
        uint16_t b = s_wk.edges[e].b;
        if (a < s_node_cnt && b < s_node_cnt) {
            if (adj_n[a] < 6) adj[a][adj_n[a]++] = b;
            if (adj_n[b] < 6) adj[b][adj_n[b]++] = a;
        }
    }

    /* Pass 1: Exact closed triangles (a < b < c) where all 3 edges exist */
    for (int a = 0; a < s_node_cnt && s_tri_cnt < MAIX_VEC3D_MAX_TRIS; a++) {
        for (int ib = 0; ib < adj_n[a] && s_tri_cnt < MAIX_VEC3D_MAX_TRIS; ib++) {
            int b = adj[a][ib];
            if (b <= a) continue;
            for (int ic = 0; ic < adj_n[a] && s_tri_cnt < MAIX_VEC3D_MAX_TRIS; ic++) {
                int c = adj[a][ic];
                if (c <= b) continue;
                /* Check if edge (b, c) exists */
                bool has_bc = false;
                for (int k = 0; k < adj_n[b]; k++) {
                    if (adj[b][k] == c) { has_bc = true; break; }
                }
                if (!has_bc) continue;

                float area2 = fabsf((s_wk.nodes[b].u - s_wk.nodes[a].u) * (s_wk.nodes[c].v - s_wk.nodes[a].v) -
                                    (s_wk.nodes[c].u - s_wk.nodes[a].u) * (s_wk.nodes[b].v - s_wk.nodes[a].v));
                if (area2 >= 24.0f) {
                    s_wk.tris[s_tri_cnt++] = (maix_vec3d_tri_t){(uint16_t)a, (uint16_t)b, (uint16_t)c};
                }
            }
        }
    }

    /* Pass 2: Complete wedges (a-b and a-c with short b-c) if closed triangle count is low */
    const float max_close2 = 75.0f * 75.0f;
    for (int a = 0; a < s_node_cnt && s_tri_cnt < MAIX_VEC3D_MAX_TRIS; a++) {
        if (adj_n[a] < 2) continue;
        for (int ib = 0; ib < adj_n[a] - 1 && s_tri_cnt < MAIX_VEC3D_MAX_TRIS; ib++) {
            int b = adj[a][ib];
            int c = adj[a][ib + 1];
            if (b == c) continue;
            int t0 = a, t1 = b, t2 = c;
            if (t0 > t1) { int t = t0; t0 = t1; t1 = t; }
            if (t1 > t2) { int t = t1; t1 = t2; t2 = t; }
            if (t0 > t1) { int t = t0; t0 = t1; t1 = t; }

            float ddx = s_wk.nodes[b].u - s_wk.nodes[c].u;
            float ddy = s_wk.nodes[b].v - s_wk.nodes[c].v;
            if (ddx * ddx + ddy * ddy > max_close2) continue;

            float area2 = fabsf((s_wk.nodes[t1].u - s_wk.nodes[t0].u) * (s_wk.nodes[t2].v - s_wk.nodes[t0].v) -
                                (s_wk.nodes[t2].u - s_wk.nodes[t0].u) * (s_wk.nodes[t1].v - s_wk.nodes[t0].v));
            if (area2 < 32.0f) continue;

            bool dup = false;
            for (int t = 0; t < s_tri_cnt; t++) {
                if (s_wk.tris[t].a == t0 && s_wk.tris[t].b == t1 && s_wk.tris[t].c == t2) { dup = true; break; }
            }
            if (!dup) {
                s_wk.tris[s_tri_cnt++] = (maix_vec3d_tri_t){(uint16_t)t0, (uint16_t)t1, (uint16_t)t2};
            }
        }
    }
    s_st.tri_count = s_tri_cnt;
}

static inline float edge_fn(float ax, float ay, float bx, float by, float px, float py)
{
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

/* Cut out the live camera picture strictly inside each triangle, then apply a
 * mask-aware 3x3 Gaussian filter over every pixel and its 8 neighbors ([1 2 1; 2 4 2; 1 2 1])
 * and store the result as the 3D mesh texture atlas (s_wk.tex_rgb565). */
static void bake_triangle_textures(const uint16_t *fb320)
{
    if (!fb320 || s_tri_cnt <= 0 || !s_wk.tex_raw || !s_wk.tex_rgb565 || !s_wk.tex_mask) return;

    memset(s_wk.tex_mask,   0, MAIX_CAM_W * MAIX_CAM_H);
    memset(s_wk.tex_raw,    0, MAIX_CAM_W * MAIX_CAM_H * sizeof(uint16_t));
    memset(s_wk.tex_rgb565, 0, MAIX_CAM_W * MAIX_CAM_H * sizeof(uint16_t));

    /* Snapshot exact baked UV coordinates on all nodes */
    for (int i = 0; i < s_node_cnt; i++) {
        s_wk.nodes[i].tu = clamp_f(s_wk.nodes[i].u, 0.0f, (float)(MAIX_CAM_W - 1));
        s_wk.nodes[i].tv = clamp_f(s_wk.nodes[i].v, 0.0f, (float)(MAIX_CAM_H - 1));
    }

    /* Step A: Cut out camera pixels strictly inside every triangle */
    int min_gx = MAIX_CAM_W, min_gy = MAIX_CAM_H, max_gx = 0, max_gy = 0;
    for (int t = 0; t < s_tri_cnt; t++) {
        const maix_vec3d_node_t *na = &s_wk.nodes[s_wk.tris[t].a];
        const maix_vec3d_node_t *nb = &s_wk.nodes[s_wk.tris[t].b];
        const maix_vec3d_node_t *nc = &s_wk.nodes[s_wk.tris[t].c];
        float ax = na->tu, ay = na->tv;
        float bx = nb->tu, by = nb->tv;
        float cx = nc->tu, cy = nc->tv;
        float area = edge_fn(ax, ay, bx, by, cx, cy);
        if (fabsf(area) < 4.0f) continue;
        if (area < 0.0f) {
            float tx = bx, ty = by; bx = cx; by = cy; cx = tx; cy = ty;
        }

        int x0 = clamp_i((int)floorf(fminf(ax, fminf(bx, cx))), 0, MAIX_CAM_W - 1);
        int x1 = clamp_i((int)ceilf (fmaxf(ax, fmaxf(bx, cx))), 0, MAIX_CAM_W - 1);
        int y0 = clamp_i((int)floorf(fminf(ay, fminf(by, cy))), 0, MAIX_CAM_H - 1);
        int y1 = clamp_i((int)ceilf (fmaxf(ay, fmaxf(by, cy))), 0, MAIX_CAM_H - 1);
        if (x0 < min_gx) min_gx = x0;
        if (y0 < min_gy) min_gy = y0;
        if (x1 > max_gx) max_gx = x1;
        if (y1 > max_gy) max_gy = y1;

        for (int y = y0; y <= y1; y++) {
            float py = (float)y + 0.5f;
            int row = y * MAIX_CAM_W;
            for (int x = x0; x <= x1; x++) {
                float px = (float)x + 0.5f;
                if (edge_fn(ax, ay, bx, by, px, py) >= 0.0f &&
                    edge_fn(bx, by, cx, cy, px, py) >= 0.0f &&
                    edge_fn(cx, cy, ax, ay, px, py) >= 0.0f) {
                    int idx = row + x;
                    s_wk.tex_raw[idx] = fb320[idx];
                    s_wk.tex_mask[idx] = 1;
                }
            }
        }
    }

    if (min_gx > max_gx || min_gy > max_gy) return;

    /* Step B: 3x3 Gaussian filter over each cut-out pixel and its 8 neighbors
     * Kernel weights: corners=1, edges=2, center=4 (normalized by active mask weight
     * so triangle borders never bleed black outside pixels into the texture!) */
    static const int8_t kw[9] = {1, 2, 1, 2, 4, 2, 1, 2, 1};
    static const int8_t dx8[9] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
    static const int8_t dy8[9] = {-1,-1,-1,  0, 0, 0,  1, 1, 1};

    for (int y = min_gy; y <= max_gy; y++) {
        int row = y * MAIX_CAM_W;
        for (int x = min_gx; x <= max_gx; x++) {
            int idx = row + x;
            if (!s_wk.tex_mask[idx]) continue;

            int sr = 0, sg = 0, sb = 0, sw = 0;
            for (int k = 0; k < 9; k++) {
                int nx = x + dx8[k];
                int ny = y + dy8[k];
                if (nx < 0 || nx >= MAIX_CAM_W || ny < 0 || ny >= MAIX_CAM_H) continue;
                int ni = ny * MAIX_CAM_W + nx;
                if (!s_wk.tex_mask[ni]) continue;
                int w = kw[k];
                uint16_t p = s_wk.tex_raw[ni];
                sr += ((p >> 11) & 0x1F) * w;
                sg += ((p >> 5)  & 0x3F) * w;
                sb += (p         & 0x1F) * w;
                sw += w;
            }
            if (sw > 0) {
                int r = (sr + (sw >> 1)) / sw;
                int g = (sg + (sw >> 1)) / sw;
                int b = (sb + (sw >> 1)) / sw;
                s_wk.tex_rgb565[idx] = (uint16_t)((r << 11) | (g << 5) | b);
            }
        }
    }

    s_st.has_texture = true;
    s_tex_dirty = false;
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

static bool klt_track_point_pyramidal(float px0, float py0, float *cx0, float *cy0, bool fast_mode)
{
    int wr = fast_mode ? 2 : 3;
    int it = fast_mode ? 3 : 4;
    /* Coarse level (80x60) */
    float p1x = px0 * 0.5f, p1y = py0 * 0.5f;
    float c1x = p1x, c1y = p1y;
    if (!klt_track_level(s_wk.pyr_prev, s_wk.pyr_curr, W1, H1, p1x, p1y, &c1x, &c1y, wr, it)) {
        return false;
    }

    /* Fine level (160x120) forward */
    float fx = c1x * 2.0f, fy = c1y * 2.0f;
    if (!klt_track_level(s_wk.y_prev, s_wk.y_curr, W0, H0, px0, py0, &fx, &fy, wr, it)) {
        return false;
    }

    if (!fast_mode) {
        /* Forward-backward consistency check */
        float bx = px0, by = py0;
        if (!klt_track_level(s_wk.y_curr, s_wk.y_prev, W0, H0, fx, fy, &bx, &by, wr, 3)) {
            return false;
        }
        float fb_err2 = (bx - px0) * (bx - px0) + (by - py0) * (by - py0);
        if (fb_err2 > 2.25f) return false; /* > 1.5 px FB error */
    }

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
        if (klt_track_point_pyramidal((float)pts_x[i], (float)pts_y[i], &cx, &cy, false)) {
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
    bool fast_klt = (s_node_cnt > 192);
    int spd_cnt = 0;
    int kept = 0;

    for (int i = 0; i < s_node_cnt; i++) {
        float px = s_wk.nodes[i].u * 0.5f;
        float py = s_wk.nodes[i].v * 0.5f;
        float cx = px, cy = py;

        if (klt_track_point_pyramidal(px, py, &cx, &cy, fast_klt)) {
            float nu = cx * 2.0f;
            float nv = cy * 2.0f;
            float vx = nu - s_wk.nodes[i].u;
            float vy = nv - s_wk.nodes[i].v;
            float sp = sqrtf(vx * vx + vy * vy);
            if (sp < 42.0f && nu >= 8.0f && nu < MAIX_CAM_W - 8.0f && nv >= 8.0f && nv < MAIX_CAM_H - 8.0f) {
                if (kept != i) s_wk.nodes[kept] = s_wk.nodes[i];
                s_wk.nodes[kept].u = nu;
                s_wk.nodes[kept].v = nv;
                s_wk.nodes[kept].vx = vx;
                s_wk.nodes[kept].vy = vy;
                s_wk.nodes[kept].track_age++;
                s_wk.speeds[spd_cnt++] = sp;
                kept++;
            }
        }
    }
    s_node_cnt = kept;
    s_st.tracked_count = kept;

    /* Compute median node speed (scene motion baseline) */
    float med_sp = 0.0f;
    if (spd_cnt >= 4) {
        qsort(s_wk.speeds, (size_t)spd_cnt, sizeof(float), float_cmp);
        med_sp = s_wk.speeds[spd_cnt / 2];
    }
    s_st.mean_flow = med_sp;

    /* Update 3D depth via relative parallax speed when camera translates cleanly */
    int ready_3d = 0;
    for (int i = 0; i < s_node_cnt; i++) {
        maix_vec3d_node_t *nd = &s_wk.nodes[i];
        if (med_sp >= 0.75f && nd->track_age >= 2) {
            float sp = sqrtf(nd->vx * nd->vx + nd->vy * nd->vy);
            float rel = (sp + 0.35f) / (med_sp + 0.35f);
            float z_meas = clamp_f(1.25f / rel, 0.35f, 2.80f);
            float alpha = clamp_f(0.18f * (1.0f - 0.65f * nd->depth_conf), 0.05f, 0.25f);
            nd->z = nd->z * (1.0f - alpha) + z_meas * alpha;
            nd->depth_conf = clamp_f(nd->depth_conf + 0.06f * fminf(med_sp, 4.0f) * 0.5f, 0.0f, 1.0f);
        }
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
    build_vector_triangles();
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
        const maix_vec3d_node_t *na = &s_wk.nodes[s_wk.edges[e].a];
        const maix_vec3d_node_t *nb = &s_wk.nodes[s_wk.edges[e].b];
        uint16_t col = depth_to_color565(0.5f * (na->z + nb->z), 0.5f * (na->depth_conf + nb->depth_conf));
        maix_draw_line(fb, MAIX_CAM_W, MAIX_CAM_H, (int)na->u, (int)na->v, (int)nb->u, (int)nb->v, col, 1);
    }

    /* Draw tracked crossing nodes + motion vectors */
    int nrad = (s_node_cnt > 256) ? 1 : 2;
    for (int i = 0; i < s_node_cnt; i++) {
        const maix_vec3d_node_t *nd = &s_wk.nodes[i];
        uint16_t col = depth_to_color565(nd->z, nd->depth_conf);
        maix_draw_circle(fb, MAIX_CAM_W, MAIX_CAM_H, (int)nd->u, (int)nd->v, nrad, col, -1);
        if (s_node_cnt <= 256 && fabsf(nd->vx) + fabsf(nd->vy) > 1.2f) {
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
            cx_c += s_wk.nodes[i].x;
            cy_c += s_wk.nodes[i].y;
            cz_c += s_wk.nodes[i].z;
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

    /* Project all 3D nodes into PSRAM scratch buffers */
    for (int i = 0; i < s_node_cnt; i++) {
        s_wk.proj_vis[i] = project_3d(s_wk.nodes[i].x, s_wk.nodes[i].y, s_wk.nodes[i].z, cx_c, cy_c, cz_c,
                                      cyaw, syaw, cpitch, spitch, croll, sroll, s_st.view_dist,
                                      &s_wk.proj_sx[i], &s_wk.proj_sy[i], &s_wk.proj_rz[i]) ? 1 : 0;
    }

    /* Rasterize Z-buffered textured 3D triangles from the 8-neighbor Gaussian cutout atlas */
    if (s_st.has_texture && s_tri_cnt > 0 && s_wk.tex_rgb565 && s_wk.zbuf) {
        memset(s_wk.zbuf, 0xFF, MAIX_CAM_W * MAIX_CAM_H * sizeof(uint16_t));
        for (int t = 0; t < s_tri_cnt; t++) {
            int ia = s_wk.tris[t].a, ib = s_wk.tris[t].b, ic = s_wk.tris[t].c;
            if (!s_wk.proj_vis[ia] || !s_wk.proj_vis[ib] || !s_wk.proj_vis[ic]) continue;

            float x0 = (float)s_wk.proj_sx[ia], y0 = (float)s_wk.proj_sy[ia], z0 = s_wk.proj_rz[ia];
            float x1 = (float)s_wk.proj_sx[ib], y1 = (float)s_wk.proj_sy[ib], z1 = s_wk.proj_rz[ib];
            float x2 = (float)s_wk.proj_sx[ic], y2 = (float)s_wk.proj_sy[ic], z2 = s_wk.proj_rz[ic];
            float u0 = s_wk.nodes[ia].tu, v0 = s_wk.nodes[ia].tv;
            float u1 = s_wk.nodes[ib].tu, v1 = s_wk.nodes[ib].tv;
            float u2 = s_wk.nodes[ic].tu, v2 = s_wk.nodes[ic].tv;

            float area = edge_fn(x0, y0, x1, y1, x2, y2);
            if (fabsf(area) < 1.0f) continue;
            if (area < 0.0f) {
                float tf;
                tf = x1; x1 = x2; x2 = tf; tf = y1; y1 = y2; y2 = tf; tf = z1; z1 = z2; z2 = tf;
                tf = u1; u1 = u2; u2 = tf; tf = v1; v1 = v2; v2 = tf;
                area = -area;
            }
            float inv_area = 1.0f / area;

            /* Restrict rasterization to visible 240x240 LCD window (x: 40..279) */
            int minx = clamp_i((int)floorf(fminf(x0, fminf(x1, x2))), 40, 279);
            int maxx = clamp_i((int)ceilf (fmaxf(x0, fmaxf(x1, x2))), 40, 279);
            int miny = clamp_i((int)floorf(fminf(y0, fminf(y1, y2))), 0, MAIX_CAM_H - 1);
            int maxy = clamp_i((int)ceilf (fmaxf(y0, fmaxf(y1, y2))), 0, MAIX_CAM_H - 1);

            for (int py = miny; py <= maxy; py++) {
                float fy = (float)py + 0.5f;
                int row = py * MAIX_CAM_W;
                for (int px = minx; px <= maxx; px++) {
                    float fx = (float)px + 0.5f;
                    float w0 = edge_fn(x1, y1, x2, y2, fx, fy);
                    if (w0 < 0.0f) continue;
                    float w1 = edge_fn(x2, y2, x0, y0, fx, fy);
                    if (w1 < 0.0f) continue;
                    float w2 = edge_fn(x0, y0, x1, y1, fx, fy);
                    if (w2 < 0.0f) continue;

                    w0 *= inv_area; w1 *= inv_area; w2 *= inv_area;
                    float pz = w0 * z0 + w1 * z1 + w2 * z2;
                    uint16_t zq = (uint16_t)clamp_i((int)(pz * 4096.0f), 0, 65534);
                    int idx = row + px;
                    if (zq >= s_wk.zbuf[idx]) continue;

                    int tx = clamp_i((int)(w0 * u0 + w1 * u1 + w2 * u2), 0, MAIX_CAM_W - 1);
                    int ty = clamp_i((int)(w0 * v0 + w1 * v1 + w2 * v2), 0, MAIX_CAM_H - 1);
                    int ti = ty * MAIX_CAM_W + tx;
                    if (s_wk.tex_mask[ti]) {
                        s_wk.zbuf[idx] = zq;
                        fb[idx] = s_wk.tex_rgb565[ti];
                    }
                }
            }
        }
    }

    /* Draw 3D wireframe vectors (subtle overlay when textured, full depth-colored when untextured) */
    for (int e = 0; e < s_edge_cnt; e++) {
        int a = s_wk.edges[e].a;
        int b = s_wk.edges[e].b;
        if (!s_wk.proj_vis[a] || !s_wk.proj_vis[b]) continue;
        float zm = 0.5f * (s_wk.nodes[a].z + s_wk.nodes[b].z);
        uint16_t col = s_st.has_texture ? MAIX_RGB565(0, 170, 165) : depth_to_color565(zm, 1.0f);
        maix_draw_line(fb, MAIX_CAM_W, MAIX_CAM_H, s_wk.proj_sx[a], s_wk.proj_sy[a], s_wk.proj_sx[b], s_wk.proj_sy[b], col, 1);
    }

    /* Draw 3D vertices */
    for (int i = 0; i < s_node_cnt; i++) {
        if (!s_wk.proj_vis[i]) continue;
        uint16_t col = depth_to_color565(s_wk.nodes[i].z, 1.0f);
        int rad = (s_node_cnt > 256 || s_st.has_texture) ? 1 : (s_wk.proj_rz[i] < 2.2f ? 3 : 2);
        maix_draw_circle(fb, MAIX_CAM_W, MAIX_CAM_H, s_wk.proj_sx[i], s_wk.proj_sy[i], rad, col, -1);
    }

    /* Top mini header inside 240x240 visible area (x: 40..280) */
    char hdr[48];
    snprintf(hdr, sizeof(hdr), "3D %s %s T:%d",
             s_st.has_texture ? "TEX" : "VEC",
             s_st.has_hw_imu ? "IMU" : (s_st.visual_gyro ? "VG" : "MAN"),
             s_tri_cnt);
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
    s_wk.lap_buf   = (int16_t *)heap_caps_calloc(W0 * H0, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.edge_map  = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.xor_a     = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.xor_b     = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.xor_y     = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.xor_cr    = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.xor_cb    = (uint8_t *)heap_caps_calloc(W0 * H0, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.nodes     = (maix_vec3d_node_t *)heap_caps_calloc(MAIX_VEC3D_MAX_NODES, sizeof(maix_vec3d_node_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.edges     = (maix_vec3d_edge_t *)heap_caps_calloc(MAIX_VEC3D_MAX_EDGES, sizeof(maix_vec3d_edge_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.tris      = (maix_vec3d_tri_t  *)heap_caps_calloc(MAIX_VEC3D_MAX_TRIS,  sizeof(maix_vec3d_tri_t),  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.cands     = (vec3d_cand_t *)heap_caps_calloc(2048, sizeof(vec3d_cand_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.speeds    = (float *)heap_caps_calloc(MAIX_VEC3D_MAX_NODES, sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.proj_sx   = (int *)heap_caps_calloc(MAIX_VEC3D_MAX_NODES, sizeof(int), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.proj_sy   = (int *)heap_caps_calloc(MAIX_VEC3D_MAX_NODES, sizeof(int), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.proj_rz   = (float *)heap_caps_calloc(MAIX_VEC3D_MAX_NODES, sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.proj_vis  = (uint8_t *)heap_caps_calloc(MAIX_VEC3D_MAX_NODES, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.hash_head = (int16_t *)heap_caps_calloc(HASH_COLS * HASH_ROWS, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.hash_next = (int16_t *)heap_caps_calloc(MAIX_VEC3D_MAX_NODES, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.tex_raw   = (uint16_t *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.tex_rgb565= (uint16_t *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.tex_mask  = (uint8_t  *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, 1,                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_wk.zbuf      = (uint16_t *)heap_caps_calloc(MAIX_CAM_W * MAIX_CAM_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!s_wk.y_curr || !s_wk.y_prev || !s_wk.cr_curr || !s_wk.cb_curr ||
        !s_wk.pyr_curr || !s_wk.pyr_prev || !s_wk.lap_buf || !s_wk.edge_map ||
        !s_wk.xor_a || !s_wk.xor_b || !s_wk.xor_y || !s_wk.xor_cr || !s_wk.xor_cb ||
        !s_wk.nodes || !s_wk.edges || !s_wk.tris || !s_wk.cands || !s_wk.speeds ||
        !s_wk.proj_sx || !s_wk.proj_sy || !s_wk.proj_rz || !s_wk.proj_vis ||
        !s_wk.hash_head || !s_wk.hash_next || !s_wk.tex_raw || !s_wk.tex_rgb565 ||
        !s_wk.tex_mask || !s_wk.zbuf) {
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
    s_tri_cnt = 0;
    s_have_prev = false;
    s_tex_dirty = true;
    s_st.node_count = 0;
    s_st.edge_count = 0;
    s_st.tri_count = 0;
    s_st.tracked_count = 0;
    s_st.has_texture = false;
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
            build_vector_triangles();
            s_tex_dirty = true;
        } else {
            track_nodes_and_update_3d(fb_320x240);
        }
        /* Periodically cut out triangle pictures and run 8-neighbor Gaussian texture bake
         * (every 6th scan frame or whenever freshly seeded, BEFORE drawing overlays onto fb!) */
        s_scan_frame_cnt++;
        if (s_tri_cnt > 0 && (s_tex_dirty || (s_scan_frame_cnt % 6) == 0)) {
            bake_triangle_textures(fb_320x240);
        }
        s_have_prev = true;
        s_st.node_count = s_node_cnt;
        s_st.edge_count = s_edge_cnt;
        s_st.tri_count  = s_tri_cnt;
        render_scan_overlay(fb_320x240);
    } else {
        /* If user switched to 3D VIEW before first texture bake, bake once immediately */
        if (s_tri_cnt > 0 && !s_st.has_texture) {
            bake_triangle_textures(fb_320x240);
        }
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
    int best = 0;
    int best_d = abs(s_target_nodes - k_node_steps[0]);
    for (int i = 1; i < k_node_step_count; i++) {
        int d = abs(s_target_nodes - k_node_steps[i]);
        if (d < best_d) { best_d = d; best = i; }
    }
    s_target_step_idx = best;
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_node_cnt > s_target_nodes) s_node_cnt = s_target_nodes;
        xSemaphoreGive(s_lock);
    }
}

void maix_vec3d_step_target_nodes(int delta)
{
    int nxt = clamp_i(s_target_step_idx + (delta > 0 ? 1 : -1), 0, k_node_step_count - 1);
    s_target_step_idx = nxt;
    s_target_nodes = k_node_steps[nxt];
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_node_cnt > s_target_nodes) s_node_cnt = s_target_nodes;
        xSemaphoreGive(s_lock);
    }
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

bool maix_vec3d_export_texture_jpeg(uint8_t *dst, size_t dst_cap, size_t *out_len)
{
    if (!dst || !out_len || !s_wk.tex_rgb565 || !s_st.has_texture) return false;
    uint16_t *snap = (uint16_t *)heap_caps_malloc(MAIX_CAM_W * MAIX_CAM_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!snap) return false;
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        memcpy(snap, s_wk.tex_rgb565, MAIX_CAM_W * MAIX_CAM_H * sizeof(uint16_t));
        xSemaphoreGive(s_lock);
    }
    bool ok = maix_cam_encode_jpeg_buf(snap, MAIX_CAM_W, MAIX_CAM_H, 82, dst, dst_cap, out_len);
    free(snap);
    return ok;
}

char *maix_vec3d_export_threejs_json(void)
{
    maix_vec3d_node_t *nodes = (maix_vec3d_node_t *)heap_caps_malloc(MAIX_VEC3D_MAX_NODES * sizeof(maix_vec3d_node_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    maix_vec3d_edge_t *edges = (maix_vec3d_edge_t *)heap_caps_malloc(MAIX_VEC3D_MAX_EDGES * sizeof(maix_vec3d_edge_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    maix_vec3d_tri_t  *tris  = (maix_vec3d_tri_t  *)heap_caps_malloc(MAIX_VEC3D_MAX_TRIS  * sizeof(maix_vec3d_tri_t),  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!nodes || !edges || !tris) {
        free(nodes); free(edges); free(tris);
        return NULL;
    }
    int nc = 0, ec = 0, tc = 0;
    bool has_tex = false;

    if (s_lock && s_wk.nodes && s_wk.edges && s_wk.tris) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        nc = s_node_cnt;
        ec = s_edge_cnt;
        tc = s_tri_cnt;
        has_tex = s_st.has_texture;
        if (nc > 0) memcpy(nodes, s_wk.nodes, (size_t)nc * sizeof(nodes[0]));
        if (ec > 0) memcpy(edges, s_wk.edges, (size_t)ec * sizeof(edges[0]));
        if (tc > 0) memcpy(tris,  s_wk.tris,  (size_t)tc * sizeof(tris[0]));
        xSemaphoreGive(s_lock);
    }

    /* Standard Three.js BufferGeometry JSON with textured triangles (position + uv + color)
     * plus compact nodes/edges/triangles graph arrays for the /3d viewer */
    cJSON *root = cJSON_CreateObject();
    cJSON *meta = cJSON_AddObjectToObject(root, "metadata");
    cJSON_AddNumberToObject(meta, "version", 4.6);
    cJSON_AddStringToObject(meta, "type", "BufferGeometry");
    cJSON_AddStringToObject(meta, "generator", "ESP32-P4-EYE MaixOS Vec3D Textured SfM");
    cJSON_AddBoolToObject(root, "hasTexture", has_tex);
    cJSON_AddStringToObject(root, "textureUrl", "/api/vec3d/texture.jpg");

    cJSON *data = cJSON_AddObjectToObject(root, "data");
    cJSON *attrs = cJSON_AddObjectToObject(data, "attributes");

    cJSON *pos = cJSON_AddObjectToObject(attrs, "position");
    cJSON_AddNumberToObject(pos, "itemSize", 3);
    cJSON_AddStringToObject(pos, "type", "Float32Array");
    cJSON *pos_arr = cJSON_AddArrayToObject(pos, "array");

    cJSON *uv = cJSON_AddObjectToObject(attrs, "uv");
    cJSON_AddNumberToObject(uv, "itemSize", 2);
    cJSON_AddStringToObject(uv, "type", "Float32Array");
    cJSON *uv_arr = cJSON_AddArrayToObject(uv, "array");

    cJSON *col = cJSON_AddObjectToObject(attrs, "color");
    cJSON_AddNumberToObject(col, "itemSize", 3);
    cJSON_AddStringToObject(col, "type", "Float32Array");
    cJSON *col_arr = cJSON_AddArrayToObject(col, "array");

    if (tc > 0) {
        for (int t = 0; t < tc; t++) {
            const maix_vec3d_node_t *v[3] = {&nodes[tris[t].a], &nodes[tris[t].b], &nodes[tris[t].c]};
            for (int k = 0; k < 3; k++) {
                cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(v[k]->x));
                cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(v[k]->y));
                cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(-v[k]->z));
                cJSON_AddItemToArray(uv_arr,  cJSON_CreateNumber(v[k]->tu / (float)MAIX_CAM_W));
                cJSON_AddItemToArray(uv_arr,  cJSON_CreateNumber(1.0f - v[k]->tv / (float)MAIX_CAM_H));
                cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(v[k]->r / 255.0));
                cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(v[k]->g / 255.0));
                cJSON_AddItemToArray(col_arr, cJSON_CreateNumber(v[k]->b / 255.0));
            }
        }
    } else {
        for (int e = 0; e < ec; e++) {
            const maix_vec3d_node_t *a = &nodes[edges[e].a];
            const maix_vec3d_node_t *b = &nodes[edges[e].b];
            cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(a->x));
            cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(a->y));
            cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(-a->z));
            cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(b->x));
            cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(b->y));
            cJSON_AddItemToArray(pos_arr, cJSON_CreateNumber(-b->z));
        }
    }

    /* Compact graph arrays for fast /3d viewer: [x, y, z, r, g, b, tu, tv] */
    cJSON *narr = cJSON_AddArrayToObject(root, "nodes");
    for (int i = 0; i < nc; i++) {
        cJSON *n = cJSON_CreateArray();
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].x));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].y));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(-nodes[i].z));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].r));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].g));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].b));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].tu));
        cJSON_AddItemToArray(n, cJSON_CreateNumber(nodes[i].tv));
        cJSON_AddItemToArray(narr, n);
    }
    cJSON *earr = cJSON_AddArrayToObject(root, "edges");
    for (int e = 0; e < ec; e++) {
        cJSON *ed = cJSON_CreateArray();
        cJSON_AddItemToArray(ed, cJSON_CreateNumber(edges[e].a));
        cJSON_AddItemToArray(ed, cJSON_CreateNumber(edges[e].b));
        cJSON_AddItemToArray(earr, ed);
    }
    cJSON *tarr = cJSON_AddArrayToObject(root, "triangles");
    for (int t = 0; t < tc; t++) {
        cJSON *tr = cJSON_CreateArray();
        cJSON_AddItemToArray(tr, cJSON_CreateNumber(tris[t].a));
        cJSON_AddItemToArray(tr, cJSON_CreateNumber(tris[t].b));
        cJSON_AddItemToArray(tr, cJSON_CreateNumber(tris[t].c));
        cJSON_AddItemToArray(tarr, tr);
    }

    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    free(nodes); free(edges); free(tris);
    return txt;
}

char *maix_vec3d_export_gltf_json(void)
{
    maix_vec3d_node_t *nodes = (maix_vec3d_node_t *)heap_caps_malloc(MAIX_VEC3D_MAX_NODES * sizeof(maix_vec3d_node_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    maix_vec3d_edge_t *edges = (maix_vec3d_edge_t *)heap_caps_malloc(MAIX_VEC3D_MAX_EDGES * sizeof(maix_vec3d_edge_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    maix_vec3d_tri_t  *tris  = (maix_vec3d_tri_t  *)heap_caps_malloc(MAIX_VEC3D_MAX_TRIS  * sizeof(maix_vec3d_tri_t),  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!nodes || !edges || !tris) {
        free(nodes); free(edges); free(tris);
        return NULL;
    }
    int nc = 0, ec = 0, tc = 0;
    bool has_tex = false;

    if (s_lock && s_wk.nodes && s_wk.edges && s_wk.tris) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        nc = s_node_cnt;
        ec = s_edge_cnt;
        tc = s_tri_cnt;
        has_tex = s_st.has_texture;
        if (nc > 0) memcpy(nodes, s_wk.nodes, (size_t)nc * sizeof(nodes[0]));
        if (ec > 0) memcpy(edges, s_wk.edges, (size_t)ec * sizeof(edges[0]));
        if (tc > 0) memcpy(tris,  s_wk.tris,  (size_t)tc * sizeof(tris[0]));
        xSemaphoreGive(s_lock);
    }
    if (nc == 0) {
        memset(&nodes[0], 0, sizeof(nodes[0]));
        nc = 1;
    }

    /* Encode cut-out 8-neighbor Gaussian triangle texture atlas to embedded JPEG data URI */
    char *tex_uri = NULL;
    if (has_tex && tc > 0) {
        uint8_t *jpg = (uint8_t *)heap_caps_malloc(96 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        size_t jlen = 0;
        if (jpg && maix_vec3d_export_texture_jpeg(jpg, 96 * 1024, &jlen) && jlen > 0) {
            char *jb64 = base64_encode(jpg, jlen);
            if (jb64) {
                size_t ulen = strlen(jb64) + 32;
                tex_uri = (char *)heap_caps_malloc(ulen, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (tex_uri) snprintf(tex_uri, ulen, "data:image/jpeg;base64,%s", jb64);
                free(jb64);
            }
        }
        free(jpg);
    }

    bool use_tris = (tc > 0);
    int idx_cnt = use_tris ? (tc * 3) : (ec > 0 ? ec * 2 : 2);
    size_t pos_bytes = (size_t)nc * 3 * sizeof(float);
    size_t uv_bytes  = (size_t)nc * 2 * sizeof(float);
    size_t idx_bytes = (size_t)idx_cnt * sizeof(uint16_t);
    size_t tot_bytes = pos_bytes + uv_bytes + idx_bytes;

    uint8_t *bin = (uint8_t *)heap_caps_calloc(1, tot_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!bin) {
        free(tex_uri); free(nodes); free(edges); free(tris);
        return NULL;
    }

    float *pbuf = (float *)bin;
    float *tbuf = (float *)(bin + pos_bytes);
    uint16_t *ibuf = (uint16_t *)(bin + pos_bytes + uv_bytes);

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
        tbuf[i * 2 + 0] = nodes[i].tu / (float)MAIX_CAM_W;
        tbuf[i * 2 + 1] = nodes[i].tv / (float)MAIX_CAM_H;
    }
    if (use_tris) {
        for (int t = 0; t < tc; t++) {
            ibuf[t * 3 + 0] = tris[t].a;
            ibuf[t * 3 + 1] = tris[t].b;
            ibuf[t * 3 + 2] = tris[t].c;
        }
    } else if (ec > 0) {
        for (int e = 0; e < ec; e++) {
            ibuf[e * 2 + 0] = edges[e].a;
            ibuf[e * 2 + 1] = edges[e].b;
        }
    }

    char *b64 = base64_encode(bin, tot_bytes);
    free(bin);
    free(nodes); free(edges); free(tris);
    if (!b64) { free(tex_uri); return NULL; }

    size_t uri_len = strlen(b64) + 40;
    char *uri = (char *)heap_caps_malloc(uri_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!uri) { free(b64); free(tex_uri); return NULL; }
    snprintf(uri, uri_len, "data:application/octet-stream;base64,%s", b64);
    free(b64);

    cJSON *root = cJSON_CreateObject();
    cJSON *asset = cJSON_AddObjectToObject(root, "asset");
    cJSON_AddStringToObject(asset, "version", "2.0");
    cJSON_AddStringToObject(asset, "generator", "ESP32-P4-EYE MaixOS Textured Vec3D");
    cJSON_AddNumberToObject(root, "scene", 0);

    cJSON *scenes = cJSON_AddArrayToObject(root, "scenes");
    cJSON *sc = cJSON_CreateObject();
    cJSON *sn = cJSON_AddArrayToObject(sc, "nodes");
    cJSON_AddItemToArray(sn, cJSON_CreateNumber(0));
    cJSON_AddItemToArray(scenes, sc);

    cJSON *gnodes = cJSON_AddArrayToObject(root, "nodes");
    cJSON *gn = cJSON_CreateObject();
    cJSON_AddNumberToObject(gn, "mesh", 0);
    cJSON_AddStringToObject(gn, "name", "Vec3D_TexturedMesh");
    cJSON_AddItemToArray(gnodes, gn);

    cJSON *meshes = cJSON_AddArrayToObject(root, "meshes");
    cJSON *mesh = cJSON_CreateObject();
    cJSON *prims = cJSON_AddArrayToObject(mesh, "primitives");
    cJSON *pr = cJSON_CreateObject();
    cJSON *pa = cJSON_AddObjectToObject(pr, "attributes");
    cJSON_AddNumberToObject(pa, "POSITION", 0);
    cJSON_AddNumberToObject(pa, "TEXCOORD_0", 1);
    cJSON_AddNumberToObject(pr, "indices", 2);
    cJSON_AddNumberToObject(pr, "mode", use_tris ? 4 : 1); /* 4 = GL_TRIANGLES, 1 = GL_LINES */
    if (tex_uri) {
        cJSON_AddNumberToObject(pr, "material", 0);
    }
    cJSON_AddItemToArray(prims, pr);
    cJSON_AddItemToArray(meshes, mesh);

    if (tex_uri) {
        cJSON *mats = cJSON_AddArrayToObject(root, "materials");
        cJSON *mat = cJSON_CreateObject();
        cJSON_AddStringToObject(mat, "name", "GaussianTriAtlas");
        cJSON_AddBoolToObject(mat, "doubleSided", true);
        cJSON *pbr = cJSON_AddObjectToObject(mat, "pbrMetallicRoughness");
        cJSON *bct = cJSON_AddObjectToObject(pbr, "baseColorTexture");
        cJSON_AddNumberToObject(bct, "index", 0);
        cJSON_AddNumberToObject(pbr, "metallicFactor", 0.0);
        cJSON_AddNumberToObject(pbr, "roughnessFactor", 0.9);
        cJSON_AddItemToArray(mats, mat);

        cJSON *texs = cJSON_AddArrayToObject(root, "textures");
        cJSON *tx = cJSON_CreateObject();
        cJSON_AddNumberToObject(tx, "source", 0);
        cJSON_AddItemToArray(texs, tx);

        cJSON *imgs = cJSON_AddArrayToObject(root, "images");
        cJSON *im = cJSON_CreateObject();
        cJSON_AddStringToObject(im, "mimeType", "image/jpeg");
        cJSON_AddStringToObject(im, "uri", tex_uri);
        cJSON_AddItemToArray(imgs, im);
        free(tex_uri);
    }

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
    cJSON_AddNumberToObject(bv1, "byteLength", (double)uv_bytes); cJSON_AddNumberToObject(bv1, "target", 34962);
    cJSON_AddItemToArray(bvs, bv1);

    cJSON *bv2 = cJSON_CreateObject();
    cJSON_AddNumberToObject(bv2, "buffer", 0); cJSON_AddNumberToObject(bv2, "byteOffset", (double)(pos_bytes + uv_bytes));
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
    cJSON_AddNumberToObject(ac1, "count", nc); cJSON_AddStringToObject(ac1, "type", "VEC2");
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
    char p_three[96], p_gltf[96], p_tex[96];
    if (maix_hw_sd_mounted()) {
        snprintf(p_three, sizeof(p_three), "%s/models/vec3d_%04lu.three.json", MAIX_SD_ROOT, (unsigned long)s_save_idx);
        snprintf(p_gltf,  sizeof(p_gltf),  "%s/models/vec3d_%04lu.gltf",       MAIX_SD_ROOT, (unsigned long)s_save_idx);
        snprintf(p_tex,   sizeof(p_tex),   "%s/models/vec3d_%04lu_tex.jpg",    MAIX_SD_ROOT, (unsigned long)s_save_idx);
    } else {
        snprintf(p_three, sizeof(p_three), "%s/vec3d_%04lu.three.json", MAIX_SPIFFS_ROOT, (unsigned long)s_save_idx);
        snprintf(p_gltf,  sizeof(p_gltf),  "%s/vec3d_%04lu.gltf",       MAIX_SPIFFS_ROOT, (unsigned long)s_save_idx);
        snprintf(p_tex,   sizeof(p_tex),   "%s/vec3d_%04lu_tex.jpg",    MAIX_SPIFFS_ROOT, (unsigned long)s_save_idx);
    }

    bool ok = false;
    /* 1. Save cut-out 8-neighbor Gaussian triangle texture atlas as JPEG */
    uint8_t *jpg = (uint8_t *)heap_caps_malloc(96 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t jlen = 0;
    if (jpg && maix_vec3d_export_texture_jpeg(jpg, 96 * 1024, &jlen) && jlen > 0) {
        FILE *f = fopen(p_tex, "wb");
        if (f) {
            fwrite(jpg, 1, jlen, f);
            fclose(f);
            ok = true;
        }
    }
    free(jpg);

    /* 2. Save Three.js BufferGeometry JSON */
    char *jthree = maix_vec3d_export_threejs_json();
    if (jthree) {
        FILE *f = fopen(p_three, "wb");
        if (f) {
            fwrite(jthree, 1, strlen(jthree), f);
            fclose(f);
            ok = true;
        }
        free(jthree);
    }

    /* 3. Save self-contained textured glTF 2.0 */
    char *jgltf = maix_vec3d_export_gltf_json();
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
        ESP_LOGI(TAG, "Saved textured 3D model: %s, %s, %s", p_gltf, p_three, p_tex);
        return ESP_OK;
    }
    return ESP_FAIL;
}

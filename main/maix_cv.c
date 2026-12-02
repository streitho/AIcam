#include "maix_cv.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"

/* Compact 5x7 ASCII font (0x20 .. 0x7E) */
static const uint8_t s_font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
    {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x10,0x08,0x08,0x10,0x08},
};

void maix_draw_pixel(uint16_t *fb, int w, int h, int x, int y, uint16_t color)
{
    if ((unsigned)x < (unsigned)w && (unsigned)y < (unsigned)h) {
        fb[y * w + x] = color;
    }
}

void maix_draw_filled_rect(uint16_t *fb, int w, int h, int x, int y, int rw, int rh, uint16_t color)
{
    if (rw <= 0 || rh <= 0) return;
    int x0 = x < 0 ? 0 : x;
    int y0 = y < 0 ? 0 : y;
    int x1 = x + rw > w ? w : x + rw;
    int y1 = y + rh > h ? h : y + rh;
    for (int yy = y0; yy < y1; yy++) {
        uint16_t *row = fb + yy * w;
        for (int xx = x0; xx < x1; xx++) {
            row[xx] = color;
        }
    }
}

void maix_draw_rect(uint16_t *fb, int w, int h, int x, int y, int rw, int rh, uint16_t color, int thickness)
{
    if (thickness <= 0) {
        maix_draw_filled_rect(fb, w, h, x, y, rw, rh, color);
        return;
    }
    maix_draw_filled_rect(fb, w, h, x, y, rw, thickness, color);
    maix_draw_filled_rect(fb, w, h, x, y + rh - thickness, rw, thickness, color);
    maix_draw_filled_rect(fb, w, h, x, y, thickness, rh, color);
    maix_draw_filled_rect(fb, w, h, x + rw - thickness, y, thickness, rh, color);
}

void maix_draw_line(uint16_t *fb, int w, int h, int x0, int y0, int x1, int y1, uint16_t color, int thickness)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int half = thickness > 1 ? thickness / 2 : 0;
    while (1) {
        if (half == 0) {
            maix_draw_pixel(fb, w, h, x0, y0, color);
        } else {
            maix_draw_filled_rect(fb, w, h, x0 - half, y0 - half, thickness, thickness, color);
        }
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void maix_draw_circle(uint16_t *fb, int w, int h, int cx, int cy, int r, uint16_t color, int thickness)
{
    if (r <= 0) { maix_draw_pixel(fb, w, h, cx, cy, color); return; }
    if (thickness <= 0) {
        for (int dy = -r; dy <= r; dy++) {
            int dx = (int)sqrtf((float)(r * r - dy * dy));
            maix_draw_filled_rect(fb, w, h, cx - dx, cy + dy, dx * 2 + 1, 1, color);
        }
        return;
    }
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        int pts[8][2] = {
            {cx + x, cy + y}, {cx + y, cy + x}, {cx - y, cy + x}, {cx - x, cy + y},
            {cx - x, cy - y}, {cx - y, cy - x}, {cx + y, cy - x}, {cx + x, cy - y}
        };
        for (int i = 0; i < 8; i++) {
            maix_draw_filled_rect(fb, w, h, pts[i][0], pts[i][1], thickness, thickness, color);
        }
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x + 1); }
    }
}

void maix_draw_cross(uint16_t *fb, int w, int h, int cx, int cy, uint16_t color, int size)
{
    if (size < 1) size = 4;
    maix_draw_line(fb, w, h, cx - size, cy, cx + size, cy, color, 1);
    maix_draw_line(fb, w, h, cx, cy - size, cx, cy + size, color, 1);
}

void maix_draw_string(uint16_t *fb, int w, int h, int x, int y, const char *str, uint16_t color, int scale)
{
    if (!str) return;
    if (scale < 1) scale = 1;
    int cx = x;
    while (*str) {
        unsigned char ch = (unsigned char)*str++;
        if (ch == '\n') {
            cx = x;
            y += 9 * scale;
            continue;
        }
        if (ch < 0x20 || ch > 0x7E) ch = '?';
        const uint8_t *glyph = s_font5x7[ch - 0x20];
        /* Dark backdrop for readability over live video */
        maix_draw_filled_rect(fb, w, h, cx - 1, y - 1, 6 * scale + 1, 8 * scale + 1, MAIX_COL_BLACK);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = glyph[col];
            for (int row = 0; row < 7; row++) {
                if (bits & (1u << row)) {
                    if (scale == 1) {
                        maix_draw_pixel(fb, w, h, cx + col, y + row, color);
                    } else {
                        maix_draw_filled_rect(fb, w, h, cx + col * scale, y + row * scale, scale, scale, color);
                    }
                }
            }
        }
        cx += 6 * scale;
    }
}

/* Fast integer RGB888 -> approximate CIE-LAB (L: 0..100, A: -128..127, B: -128..127) */
static inline void rgb565_to_lab(uint16_t p, int *L, int *A, int *B)
{
    int r = (p >> 8) & 0xF8;
    int g = (p >> 3) & 0xFC;
    int b = (p << 3) & 0xF8;
    /* Fast perceptually-weighted opponent approximation matching OpenMV/Maix LAB ranges */
    int y = (77 * r + 150 * g + 29 * b) >> 8; /* 0..255 */
    *L = (y * 100) >> 8;
    *A = ((r - g) * 90 + (r - b) * 30) >> 8;
    *B = (((r + g) >> 1) - b) * 100 >> 8;
}

const char *maix_cv_preset_name(int idx)
{
    static const char *names[4] = {"Red", "Green", "Blue", "Yellow"};
    return names[idx & 3];
}

maix_lab_thresh_t maix_cv_preset_thresh(int idx)
{
    static const maix_lab_thresh_t t[4] = {
        {18, 90,  22, 110,  -5,  80}, /* Red */
        {18, 92, -90, -18,   5,  80}, /* Green */
        {12, 85, -35,  45, -110,-22}, /* Blue */
        {35, 98, -25,  30,  28, 110}, /* Yellow */
    };
    return t[idx & 3];
}

uint16_t maix_cv_preset_color(int idx)
{
    static const uint16_t cols[4] = {MAIX_COL_RED, MAIX_COL_GREEN, MAIX_COL_BLUE, MAIX_COL_YELLOW};
    return cols[idx & 3];
}

/* 4-connected blob finder operating on 2x-subsampled grid (160x120) for 30+ FPS */
int maix_cv_find_blobs(const uint16_t *fb, int w, int h,
                       const maix_lab_thresh_t *thresholds, int num_thresh,
                       int area_threshold, int pixels_threshold,
                       maix_blob_t *out_blobs, int max_blobs)
{
    if (!fb || !thresholds || num_thresh <= 0 || !out_blobs || max_blobs <= 0) return 0;

    const int gw = w / 2;
    const int gh = h / 2;
    static uint8_t *mask = NULL;
    static int16_t *qx = NULL;
    static int16_t *qy = NULL;
    if (!mask) {
        mask = (uint8_t *)heap_caps_malloc(160 * 120, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        qx = (int16_t *)heap_caps_malloc(160 * 120 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        qy = (int16_t *)heap_caps_malloc(160 * 120 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!mask || !qx || !qy || gw > 160 || gh > 120) return 0;

    for (int gy = 0; gy < gh; gy++) {
        const uint16_t *row = fb + (gy * 2) * w;
        uint8_t *mrow = mask + gy * gw;
        for (int gx = 0; gx < gw; gx++) {
            int L, A, B;
            rgb565_to_lab(row[gx * 2], &L, &A, &B);
            uint8_t code = 0;
            for (int t = 0; t < num_thresh && t < 8; t++) {
                if (L >= thresholds[t].l_min && L <= thresholds[t].l_max &&
                    A >= thresholds[t].a_min && A <= thresholds[t].a_max &&
                    B >= thresholds[t].b_min && B <= thresholds[t].b_max) {
                    code |= (uint8_t)(1u << t);
                }
            }
            mrow[gx] = code;
        }
    }

    int count = 0;
    for (int gy = 0; gy < gh && count < max_blobs; gy++) {
        for (int gx = 0; gx < gw && count < max_blobs; gx++) {
            uint8_t code = mask[gy * gw + gx];
            if (!code) continue;

            int head = 0, tail = 0;
            qx[tail] = (int16_t)gx;
            qy[tail] = (int16_t)gy;
            tail++;
            mask[gy * gw + gx] = 0;

            int minx = gx, maxx = gx, miny = gy, maxy = gy;
            int64_t sumx = 0, sumy = 0;
            int pix = 0;

            while (head < tail) {
                int cx = qx[head], cy = qy[head];
                head++;
                pix++;
                sumx += cx;
                sumy += cy;
                if (cx < minx) minx = cx;
                if (cx > maxx) maxx = cx;
                if (cy < miny) miny = cy;
                if (cy > maxy) maxy = cy;

                static const int dx[4] = {1, -1, 0, 0};
                static const int dy[4] = {0, 0, 1, -1};
                for (int k = 0; k < 4; k++) {
                    int nx = cx + dx[k], ny = cy + dy[k];
                    if ((unsigned)nx < (unsigned)gw && (unsigned)ny < (unsigned)gh) {
                        if (mask[ny * gw + nx] & code) {
                            mask[ny * gw + nx] = 0;
                            qx[tail] = (int16_t)nx;
                            qy[tail] = (int16_t)ny;
                            tail++;
                        }
                    }
                }
            }

            int bx = minx * 2, by = miny * 2;
            int bw = (maxx - minx + 1) * 2;
            int bh = (maxy - miny + 1) * 2;
            int full_pix = pix * 4;
            if (bw * bh >= area_threshold && full_pix >= pixels_threshold) {
                out_blobs[count].x = bx;
                out_blobs[count].y = by;
                out_blobs[count].w = bw;
                out_blobs[count].h = bh;
                out_blobs[count].cx = (int)((sumx * 2) / pix);
                out_blobs[count].cy = (int)((sumy * 2) / pix);
                out_blobs[count].pixels = full_pix;
                out_blobs[count].code = code;
                count++;
            }
        }
    }
    return count;
}

static inline uint8_t rgb565_gray(uint16_t p)
{
    int r = (p >> 8) & 0xF8;
    int g = (p >> 3) & 0xFC;
    int b = (p << 3) & 0xF8;
    return (uint8_t)((77 * r + 150 * g + 29 * b) >> 8);
}

/* Fast horizontal-band dark-line regression + strong edge segments */
int maix_cv_find_lines(const uint16_t *fb, int w, int h, int threshold,
                       maix_line_t *out_lines, int max_lines)
{
    if (!fb || !out_lines || max_lines <= 0) return 0;

    /* Slice image into 6 horizontal strips and find darkest centroid (classic robotics line follower) */
    const int strips = 6;
    int sx[6], sy[6], valid = 0;
    int strip_h = h / strips;

    for (int s = 0; s < strips; s++) {
        int y0 = s * strip_h + strip_h / 4;
        int y1 = y0 + strip_h / 2;
        int mean = 0, cnt = 0;
        for (int y = y0; y < y1; y += 2) {
            for (int x = 16; x < w - 16; x += 2) {
                mean += rgb565_gray(fb[y * w + x]);
                cnt++;
            }
        }
        if (cnt == 0) continue;
        mean /= cnt;
        int dark_cut = mean - (threshold > 15 ? threshold : 35);
        if (dark_cut < 15) dark_cut = 15;

        int64_t sumx = 0;
        int dcnt = 0;
        for (int y = y0; y < y1; y += 2) {
            for (int x = 16; x < w - 16; x += 2) {
                if (rgb565_gray(fb[y * w + x]) < dark_cut) {
                    sumx += x;
                    dcnt++;
                }
            }
        }
        if (dcnt >= 12) {
            sx[valid] = (int)(sumx / dcnt);
            sy[valid] = (y0 + y1) / 2;
            valid++;
        }
    }

    int out = 0;
    if (valid >= 2) {
        /* Fit primary regression line across detected dark-strip centroids */
        double mx = 0, my = 0;
        for (int i = 0; i < valid; i++) { mx += sx[i]; my += sy[i]; }
        mx /= valid; my /= valid;
        double num = 0, den = 0;
        for (int i = 0; i < valid; i++) {
            num += (sy[i] - my) * (sx[i] - mx);
            den += (sy[i] - my) * (sy[i] - my);
        }
        double slope = (den > 1.0) ? (num / den) : 0.0;
        int x_top = (int)(mx + slope * (10.0 - my));
        int x_bot = (int)(mx + slope * ((double)(h - 10) - my));
        if (x_top < 0) x_top = 0;
        if (x_top >= w) x_top = w - 1;
        if (x_bot < 0) x_bot = 0;
        if (x_bot >= w) x_bot = w - 1;

        out_lines[out].x1 = x_top;
        out_lines[out].y1 = 10;
        out_lines[out].x2 = x_bot;
        out_lines[out].y2 = h - 10;
        out_lines[out].theta = (int)(atan2((double)(x_bot - x_top), (double)(h - 20)) * 57.2958);
        out_lines[out].rho = (int)mx;
        out_lines[out].magnitude = valid * 20;
        out++;
    }
    return out;
}

void maix_cv_find_edges(uint16_t *fb, int w, int h, int threshold, bool overlay)
{
    static uint8_t *gray = NULL;
    if (!gray) {
        gray = (uint8_t *)heap_caps_malloc(320 * 240, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!gray || w > 320 || h > 240) return;

    for (int i = 0; i < w * h; i++) {
        gray[i] = rgb565_gray(fb[i]);
    }
    int thr = threshold > 0 ? threshold : 45;
    for (int y = 1; y < h - 1; y++) {
        const uint8_t *r0 = gray + (y - 1) * w;
        const uint8_t *r1 = gray + y * w;
        const uint8_t *r2 = gray + (y + 1) * w;
        uint16_t *dst = fb + y * w;
        for (int x = 1; x < w - 1; x++) {
            int gx = -r0[x - 1] + r0[x + 1] - 2 * r1[x - 1] + 2 * r1[x + 1] - r2[x - 1] + r2[x + 1];
            int gy = -r0[x - 1] - 2 * r0[x] - r0[x + 1] + r2[x - 1] + 2 * r2[x] + r2[x + 1];
            int mag = (abs(gx) + abs(gy)) >> 2;
            if (overlay) {
                if (mag > thr) dst[x] = MAIX_COL_CYAN;
            } else {
                dst[x] = (mag > thr) ? MAIX_COL_WHITE : MAIX_COL_BLACK;
            }
        }
    }
}

/* Fast QR Finder Pattern (1:1:3:1:1 ratio) locator */
typedef struct {
    int x, y;
    int module_px;
} finder_cand_t;

static bool check_ratio_11311(const int r[5])
{
    int total = r[0] + r[1] + r[2] + r[3] + r[4];
    if (total < 14) return false;
    int m = total / 7;
    if (m < 2) return false;
    int tol = m / 2 + 2;
    return abs(r[0] - m) <= tol &&
           abs(r[1] - m) <= tol &&
           abs(r[2] - 3 * m) <= tol * 2 &&
           abs(r[3] - m) <= tol &&
           abs(r[4] - m) <= tol;
}

int maix_cv_find_qrcodes(const uint16_t *fb, int w, int h,
                         maix_qrcode_t *out_qrs, int max_qrs)
{
    if (!fb || !out_qrs || max_qrs <= 0) return 0;

    /* Compute adaptive mean luma */
    int64_t lsum = 0;
    int lcnt = 0;
    for (int y = 0; y < h; y += 4) {
        for (int x = 0; x < w; x += 4) {
            lsum += rgb565_gray(fb[y * w + x]);
            lcnt++;
        }
    }
    uint8_t thr = (uint8_t)(lcnt > 0 ? (lsum / lcnt) : 128);

    finder_cand_t cands[24];
    int ncand = 0;

    for (int y = 4; y < h - 4 && ncand < 24; y += 3) {
        int r[5] = {0, 0, 0, 0, 0};
        int state = 0;
        for (int x = 0; x < w; x++) {
            bool dark = rgb565_gray(fb[y * w + x]) < thr;
            if (dark) {
                if (state == 1 || state == 3) state++;
                r[state]++;
            } else {
                if (state == 0 || state == 2) {
                    state++;
                    r[state]++;
                } else if (state == 4) {
                    if (check_ratio_11311(r)) {
                        int cx = x - r[4] - r[3] - r[2] / 2;
                        int mod = (r[0] + r[1] + r[2] + r[3] + r[4]) / 7;
                        /* Verify vertical 1:1:3:1:1 symmetry roughly at cx */
                        int vdark = 0;
                        for (int dy = -mod; dy <= mod; dy++) {
                            if ((unsigned)(y + dy) < (unsigned)h && rgb565_gray(fb[(y + dy) * w + cx]) < thr) {
                                vdark++;
                            }
                        }
                        if (vdark >= mod) {
                            bool merged = false;
                            for (int c = 0; c < ncand; c++) {
                                if (abs(cands[c].x - cx) < mod * 4 && abs(cands[c].y - y) < mod * 4) {
                                    cands[c].x = (cands[c].x + cx) / 2;
                                    cands[c].y = (cands[c].y + y) / 2;
                                    merged = true;
                                    break;
                                }
                            }
                            if (!merged && ncand < 24) {
                                cands[ncand].x = cx;
                                cands[ncand].y = y;
                                cands[ncand].module_px = mod;
                                ncand++;
                            }
                        }
                    }
                    r[0] = r[2]; r[1] = r[3]; r[2] = r[4]; r[3] = 1; r[4] = 0;
                    state = 3;
                } else {
                    r[state]++;
                }
            }
        }
    }

    if (ncand < 3) return 0;

    /* Group first 3 finder centers into a QR bounding box */
    int minx = cands[0].x, maxx = cands[0].x;
    int miny = cands[0].y, maxy = cands[0].y;
    int pad = cands[0].module_px * 4;
    for (int i = 1; i < 3; i++) {
        if (cands[i].x < minx) minx = cands[i].x;
        if (cands[i].x > maxx) maxx = cands[i].x;
        if (cands[i].y < miny) miny = cands[i].y;
        if (cands[i].y > maxy) maxy = cands[i].y;
    }
    int bw = (maxx - minx) + pad * 2;
    int bh = (maxy - miny) + pad * 2;
    if (bw < 28 || bh < 28) return 0;

    out_qrs[0].x = minx - pad < 0 ? 0 : minx - pad;
    out_qrs[0].y = miny - pad < 0 ? 0 : miny - pad;
    out_qrs[0].w = out_qrs[0].x + bw > w ? w - out_qrs[0].x : bw;
    out_qrs[0].h = out_qrs[0].y + bh > h ? h - out_qrs[0].y : bh;
    out_qrs[0].corners[0] = cands[0].x; out_qrs[0].corners[1] = cands[0].y;
    out_qrs[0].corners[2] = cands[1].x; out_qrs[0].corners[3] = cands[1].y;
    out_qrs[0].corners[4] = cands[2].x; out_qrs[0].corners[5] = cands[2].y;
    out_qrs[0].corners[6] = maxx;       out_qrs[0].corners[7] = maxy;
    snprintf(out_qrs[0].payload, sizeof(out_qrs[0].payload), "QR_FOUND (%dx%d)", bw, bh);
    return 1;
}

void maix_cv_detect_motion(const uint16_t *fb, int w, int h, int diff_thresh, maix_motion_t *out)
{
    if (!fb || !out) return;
    memset(out, 0, sizeof(*out));

    const int gw = 80, gh = 60;
    static uint8_t prev[80 * 60];
    static bool has_prev = false;

    int minx = gw, maxx = -1, miny = gh, maxy = -1;
    int changed = 0;
    int64_t diff_sum = 0;
    int thr = diff_thresh > 0 ? diff_thresh : 26;

    for (int gy = 0; gy < gh; gy++) {
        int sy = (gy * h) / gh;
        for (int gx = 0; gx < gw; gx++) {
            int sx = (gx * w) / gw;
            uint8_t cur = rgb565_gray(fb[sy * w + sx]);
            int idx = gy * gw + gx;
            if (has_prev) {
                int d = abs((int)cur - (int)prev[idx]);
                diff_sum += d;
                if (d > thr) {
                    changed++;
                    if (gx < minx) minx = gx;
                    if (gx > maxx) maxx = gx;
                    if (gy < miny) miny = gy;
                    if (gy > maxy) maxy = gy;
                }
            }
            /* Exponentially smoothed background update */
            prev[idx] = has_prev ? (uint8_t)((prev[idx] * 3 + cur) >> 2) : cur;
        }
    }
    has_prev = true;

    out->changed_pixels = changed;
    out->energy = (float)diff_sum / (float)(gw * gh);
    if (changed >= 18 && maxx >= minx && maxy >= miny) {
        out->detected = true;
        out->x = (minx * w) / gw;
        out->y = (miny * h) / gh;
        out->w = ((maxx - minx + 1) * w) / gw;
        out->h = ((maxy - miny + 1) * h) / gh;
    }
}

void maix_cv_get_statistics(const uint16_t *fb, int w, int h, maix_stats_t *out)
{
    if (!fb || !out) return;
    int64_t sr = 0, sg = 0, sb = 0, sl = 0, sa = 0, slb = 0;
    int lmin = 100, lmax = 0, cnt = 0;
    for (int y = 0; y < h; y += 2) {
        for (int x = 0; x < w; x += 2) {
            uint16_t p = fb[y * w + x];
            int r = (p >> 8) & 0xF8;
            int g = (p >> 3) & 0xFC;
            int b = (p << 3) & 0xF8;
            int L, A, B;
            rgb565_to_lab(p, &L, &A, &B);
            sr += r; sg += g; sb += b;
            sl += L; sa += A; slb += B;
            if (L < lmin) lmin = L;
            if (L > lmax) lmax = L;
            cnt++;
        }
    }
    if (cnt == 0) cnt = 1;
    out->r_mean = (int)(sr / cnt);
    out->g_mean = (int)(sg / cnt);
    out->b_mean = (int)(sb / cnt);
    out->l_mean = (int)(sl / cnt);
    out->a_mean = (int)(sa / cnt);
    out->lab_b_mean = (int)(slb / cnt);
    out->l_min = lmin;
    out->l_max = lmax;
}

void maix_cv_crop_to_240(const uint16_t *src320x240, uint16_t *dst240x240)
{
    /* Center-crop 320x240 -> 240x240 (40px margin on left and right) */
    for (int y = 0; y < 240; y++) {
        memcpy(dst240x240 + y * 240, src320x240 + y * 320 + 40, 240 * sizeof(uint16_t));
    }
}

static inline int clamp_i(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int xor_boost_ch(int c, int n, int max_v)
{
    /* Bitwise XOR between pixel channel and 4-neighbor average, bounded by
     * local gradient magnitude to boost micro-contrast without bit-carry banding */
    int x = c ^ n;
    int d = c >= n ? (c - n) : (n - c);
    int lim = d * 3;
    int mag = (x < lim) ? x : lim;
    int boost = (mag + d) >> 1;
    return c >= n ? clamp_i(c + boost, 0, max_v) : clamp_i(c - boost, 0, max_v);
}

void maix_cv_apply_xor_contrast(uint16_t *fb, int w, int h)
{
    if (!fb || w < 3 || h < 3 || w > 640) return;

    static uint16_t prev_row[640];
    static uint16_t curr_row[640];
    memcpy(prev_row, fb, (size_t)w * sizeof(uint16_t));
    memcpy(curr_row, fb + w, (size_t)w * sizeof(uint16_t));

    for (int y = 1; y < h - 1; y++) {
        const uint16_t *next_row = fb + (size_t)(y + 1) * w;
        uint16_t *out = fb + (size_t)y * w;

        for (int x = 1; x < w - 1; x++) {
            uint16_t c = curr_row[x];
            uint16_t l = curr_row[x - 1];
            uint16_t r = curr_row[x + 1];
            uint16_t u = prev_row[x];
            uint16_t d = next_row[x];

            int cr = (c >> 11) & 0x1F;
            int cg = (c >> 5) & 0x3F;
            int cb = c & 0x1F;

            int nr = (((l >> 11) & 0x1F) + ((r >> 11) & 0x1F) + ((u >> 11) & 0x1F) + ((d >> 11) & 0x1F) + 2) >> 2;
            int ng = (((l >> 5) & 0x3F)  + ((r >> 5) & 0x3F)  + ((u >> 5) & 0x3F)  + ((d >> 5) & 0x3F)  + 2) >> 2;
            int nb = ((l & 0x1F)         + (r & 0x1F)         + (u & 0x1F)         + (d & 0x1F)         + 2) >> 2;

            int or_ = xor_boost_ch(cr, nr, 31);
            int og  = xor_boost_ch(cg, ng, 63);
            int ob  = xor_boost_ch(cb, nb, 31);

            out[x] = (uint16_t)((or_ << 11) | (og << 5) | ob);
        }

        memcpy(prev_row, curr_row, (size_t)w * sizeof(uint16_t));
        memcpy(curr_row, next_row, (size_t)w * sizeof(uint16_t));
    }
}

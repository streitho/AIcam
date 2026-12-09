/*
 * mr60fda2_proto.h — Seeed Studio XIAO 60GHz mmWave Fall Detection Radar (MR60FDA2)
 * Multi-protocol streaming parser, Seeed MR60FDA2 binary UART codec, ESPHome Native API
 * (TCP :6053 plaintext protobuf) client engine, and USB CDC-ACM / USB-UART descriptor parser.
 *
 * Supported MR60FDA2 firmware & transport protocols:
 *   1. Official Seeed MR60FDA2 Kit V2.1 ESPHome USB-CDC / UART logs (115200 8N1, ANSI SGR):
 *        [D][binary_sensor:036]: 'Person Information': Sending [initial] state ON|OFF
 *        [D][binary_sensor:036]: 'Falling Information': Sending [initial] state ON|OFF
 *        [D][bh1750.sensor:159]: 'Seeed MR60FDA2 Illuminance': Got illuminance=14.2lx
 *        [D][sensor:094]: 'Seeed MR60FDA2 Illuminance': Sending state 14.21345 lx ...
 *        [D][seeed_mr60fda2:320]: Mounting height: 2.60, Height threshold: 0.60, Sensitivity: 15
 *        [D][select:015]: 'Set Install Height' / 'Set Height Threshold' / 'Set Sensitivity': ...
 *   2. Official Seeed MR60FDA2 Kit V2.1 ESPHome Native API over Wi-Fi (TCP port 6053, plaintext):
 *        AP "seeedstudio-mr60fda2" (192.168.4.1:6053) or STA <device-ip>:6053
 *   3. Direct Seeed MR60FDA2 60GHz radar module binary UART frames (115200 8N1):
 *        0x01 <id:2> <len:2> <type:2> <hdr_xor_not:1> <data:len> <data_xor_not:1>
 *        (types 0x0E02 fall, 0x0F09 people_exist, 0x0E06 parameters, 0x0E04/0x0E08/0x0E0A)
 *   4. Legacy custom ASCII telemetry stream:
 *        @ID,MR60FDA2,1.0
 *        $RAD,<presence>,<fall>,<dist_cm>,<vel_cms>,<energy>,<lux>
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MR60_LINE_MAX               160
#define MR60_MODEL_MAX               24
#define MR60_FW_MAX                  16
#define MR60_NODE_MAX                40
#define MR60_IP_MAX                  20
#define MR60_ESPHOME_DEFAULT_AP      "seeedstudio-mr60fda2"
#define MR60_ESPHOME_DEFAULT_AP_IP   "192.168.4.1"
#define MR60_ESPHOME_API_PORT        6053
#define MR60_API_PAYLOAD_MAX        384

#define MR60_Clamp(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))

typedef enum {
    MR60_EVT_NONE = 0,
    MR60_EVT_ID   = 1,   /* Device / firmware / config / parameter select metadata */
    MR60_EVT_RAD  = 2,   /* Live radar / illuminance / parameter telemetry update */
} mr60_event_t;

typedef enum {
    MR60_PROTO_NONE        = 0,
    MR60_PROTO_ESPHOME_LOG = 1,   /* Standard Seeed ESPHome V2.1 USB-CDC / UART logs */
    MR60_PROTO_ESPHOME_API = 2,   /* Standard Seeed ESPHome V2.1 Wi-Fi Native API (:6053) */
    MR60_PROTO_SEEED_BIN   = 3,   /* Direct Seeed MR60FDA2 binary UART frames (0x01 ...) */
    MR60_PROTO_CUSTOM_RAD  = 4,   /* Custom @ID / $RAD ASCII telemetry */
} mr60_proto_t;

typedef struct {
    bool          identified;
    mr60_proto_t  proto;
    char          model[MR60_MODEL_MAX];
    char          fw_ver[MR60_FW_MAX];
    char          node_name[MR60_NODE_MAX];
    char          node_ip[MR60_IP_MAX];

    bool          presence;
    bool          fall;
    bool          has_range_vel;
    bool          has_lux;
    int32_t       raw_presence;
    int32_t       raw_fall;
    int32_t       dist_cm;
    int32_t       vel_cms;
    int32_t       energy;
    int32_t       lux;
    float         lux_f;

    /* Official Seeed MR60FDA2 V2.1 radar parameters */
    int32_t       install_height_cm;    /* 240..300 cm (0 = unknown) */
    int32_t       height_threshold_cm;  /* 0..60 cm (-1 = unknown) */
    uint8_t       sensitivity;          /* 1..3 (0 = unknown) */
    uint8_t       raw_sensitivity;      /* 3, 15, or 30 */

    uint32_t      rad_frames;
    uint32_t      id_frames;
    uint32_t      log_lines;
    uint32_t      fall_events;
    uint32_t      bad_lines;
} mr60_sample_t;

typedef struct {
    char          line[MR60_LINE_MAX];
    uint16_t      len;
    bool          overflow;
    bool          prev_fall;
    uint8_t       ansi_state;           /* 0=normal, 1=saw ESC, 2=in CSI [..m */
    bool          bh1750_just_emitted;  /* deduplicate [bh1750.sensor] + [sensor] pair */

    /* Parallel Seeed MR60FDA2 binary UART frame state (0x01 header) */
    uint8_t       bin_buf[40];
    uint8_t       bin_pos;
    uint8_t       bin_data_len;

    char          last_raw[MR60_LINE_MAX];
} mr60_parser_t;

typedef struct {
    uint8_t       rx_state;             /* 0=ind(0x00), 1=len varint, 2=type varint, 3=body */
    uint32_t      rx_len;
    uint32_t      rx_type;
    uint32_t      rx_pos;
    uint8_t       rx_shift;
    uint8_t       payload[MR60_API_PAYLOAD_MAX];

    bool          hello_ok;
    bool          auth_ok;
    bool          entities_done;
    bool          subscribed;
    bool          ping_reply_pending;
    bool          disconnect_req;
    bool          bad_indicator;        /* true if server requires Noise encryption (0x01) */

    uint32_t      key_presence;
    uint32_t      key_fall;
    uint32_t      key_lux;
    uint32_t      key_dist;
    uint32_t      key_speed;
    uint32_t      key_energy;
    uint32_t      key_install_height;
    uint32_t      key_height_threshold;
    uint32_t      key_sensitivity;
    uint32_t      key_btn_get_params;
    uint32_t      key_btn_reset;
} mr60_esphome_api_t;

typedef enum {
    MR60_USB_NONE   = 0,
    MR60_USB_CDC    = 1,   /* Standard CDC-ACM (e.g., Espressif 303a:1001 USB-Serial-JTAG) */
    MR60_USB_CH34X  = 2,   /* QinHeng CH340/CH341/CH9102 (1a86:*) */
    MR60_USB_CP210X = 3,   /* Silicon Labs CP210x (10c4:*) */
    MR60_USB_FTDI   = 4,   /* FTDI FT232/FT231 (0403:*) */
    MR60_USB_VENDOR = 5,   /* Generic vendor bulk serial */
} mr60_usb_kind_t;

typedef struct {
    mr60_usb_kind_t kind;
    int8_t   ctrl_if;      /* -1 if none */
    int8_t   data_if;      /* >= 0 when valid */
    uint8_t  ep_in;        /* Bulk IN endpoint (0x80 | n) */
    uint8_t  ep_out;       /* Bulk OUT endpoint (0 if none) */
    uint16_t ep_in_mps;
    uint16_t ep_out_mps;
} mr60_usb_eps_t;

static inline const char *mr60_proto_name(mr60_proto_t proto)
{
    switch (proto) {
        case MR60_PROTO_ESPHOME_LOG: return "ESPHome";
        case MR60_PROTO_ESPHOME_API: return "ESPHome API";
        case MR60_PROTO_SEEED_BIN:   return "MR60 Binary";
        case MR60_PROTO_CUSTOM_RAD:  return "Custom $RAD";
        default:                     return "Detecting";
    }
}

static inline void mr60_parser_init(mr60_parser_t *p, mr60_sample_t *s)
{
    if (p) {
        memset(p, 0, sizeof(*p));
    }
    if (s) {
        memset(s, 0, sizeof(*s));
        memcpy(s->model, "MR60FDA2", 9);
        s->height_threshold_cm = -1;
    }
}

static inline void mr60_api_init(mr60_esphome_api_t *api)
{
    if (api) {
        memset(api, 0, sizeof(*api));
    }
}

static inline char mr60_tolower(char c)
{
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static inline bool mr60_ci_contains(const char *hay, size_t hlen, const char *needle)
{
    if (!hay || !needle || !needle[0]) return false;
    size_t nlen = strlen(needle);
    if (hlen < nlen) return false;
    for (size_t i = 0; i + nlen <= hlen; i++) {
        size_t j = 0;
        while (j < nlen && mr60_tolower(hay[i + j]) == mr60_tolower(needle[j])) j++;
        if (j == nlen) return true;
    }
    return false;
}

static inline uint8_t mr60_map_sensitivity_raw(uint32_t raw_val, uint8_t *out_raw)
{
    if (raw_val >= 1 && raw_val <= 3) {
        static const uint8_t k_raw[3] = { 3, 15, 30 };
        if (out_raw) *out_raw = k_raw[raw_val - 1];
        return (uint8_t)raw_val;
    }
    if (out_raw) *out_raw = (uint8_t)(raw_val > 255 ? 255 : raw_val);
    if (raw_val <= 9)  return 1; /* 3 */
    if (raw_val <= 22) return 2; /* 15 */
    return 3;                    /* 30 */
}

/* Parse a signed integer with optional leading spaces and optional fractional part ("-22.5" -> -22).
 * Advances *cur past the number and trailing spaces. Returns true if at least one digit was parsed. */
static inline bool mr60_parse_num(const char **cur, int32_t *out)
{
    const char *p = *cur;
    while (*p == ' ' || *p == '\t') p++;
    bool neg = false;
    if (*p == '-') {
        neg = true;
        p++;
    } else if (*p == '+') {
        p++;
    }
    if (*p < '0' || *p > '9') return false;
    int64_t acc = 0;
    while (*p >= '0' && *p <= '9') {
        acc = acc * 10 + (*p - '0');
        if (acc > 100000000LL) acc = 100000000LL;
        p++;
    }
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') p++;
    }
    while (*p == ' ' || *p == '\t') p++;
    *cur = p;
    *out = (int32_t)(neg ? -acc : acc);
    return true;
}

/* Parse a floating-point number without locale dependencies. Advances *cur past trailing spaces. */
static inline bool mr60_parse_float(const char **cur, float *out)
{
    const char *p = *cur;
    while (*p == ' ' || *p == '\t') p++;
    bool neg = false;
    if (*p == '-') {
        neg = true;
        p++;
    } else if (*p == '+') {
        p++;
    }
    bool has_digits = false;
    double val = 0.0;
    while (*p >= '0' && *p <= '9') {
        has_digits = true;
        val = val * 10.0 + (double)(*p - '0');
        if (val > 1e12) val = 1e12;
        p++;
    }
    if (*p == '.') {
        p++;
        double scale = 0.1;
        while (*p >= '0' && *p <= '9') {
            has_digits = true;
            val += (double)(*p - '0') * scale;
            scale *= 0.1;
            p++;
        }
    }
    if (!has_digits) return false;
    while (*p == ' ' || *p == '\t') p++;
    *cur = p;
    *out = (float)(neg ? -val : val);
    return true;
}

static inline void mr60_copy_token(char *dst, size_t cap, const char *src, size_t slen)
{
    if (!cap) return;
    while (slen > 0 && (*src == ' ' || *src == '\t')) { src++; slen--; }
    while (slen > 0 && (src[slen - 1] == ' ' || src[slen - 1] == '\t')) slen--;
    size_t k = 0;
    uint8_t ansi = 0;
    for (size_t i = 0; i < slen && k + 1 < cap; i++) {
        unsigned char c = (unsigned char)src[i];
        if (ansi == 1) {
            ansi = (c == '[') ? 2 : 0;
            continue;
        }
        if (ansi == 2) {
            if (c >= 0x40 && c <= 0x7E) ansi = 0;
            continue;
        }
        if (c == 0x1B) {
            ansi = 1;
            continue;
        }
        if (c >= 0x20 && c < 0x7F) dst[k++] = (char)c;
    }
    while (k > 0 && dst[k - 1] == ' ') k--;
    dst[k] = '\0';
}

static inline bool mr60_is_esphome_hdr(const char *q)
{
    if (q[0] != '[') return false;
    char lv = q[1];
    if (!(lv == 'D' || lv == 'I' || lv == 'C' || lv == 'W' || lv == 'E' || lv == 'V')) return false;
    if (q[2] != ']' || q[3] != '[') return false;
    const char *rb = strchr(q + 4, ']');
    return (rb != NULL && rb > q + 4 && (rb - q) < 48 && rb[1] == ':');
}

static inline bool mr60_extract_ipv4(const char *txt, char *out, size_t cap)
{
    const char *p = txt;
    while (*p == ' ' || *p == '\t') p++;
    int dots = 0, digits = 0;
    size_t k = 0;
    char tmp[MR60_IP_MAX];
    while ((*p >= '0' && *p <= '9') || *p == '.') {
        if (*p == '.') {
            if (digits == 0) return false;
            dots++;
            digits = 0;
        } else {
            digits++;
            if (digits > 3) return false;
        }
        if (k + 1 >= sizeof(tmp)) return false;
        tmp[k++] = *p++;
    }
    if (dots != 3 || digits == 0) return false;
    tmp[k] = '\0';
    if (strcmp(tmp, "0.0.0.0") == 0) return false;
    mr60_copy_token(out, cap, tmp, k);
    return true;
}

static inline mr60_event_t mr60_parse_esphome_line(mr60_parser_t *p, mr60_sample_t *s, const char *hdr)
{
    const char *tag = hdr + 4; /* after "[L][" */
    const char *rb = strchr(tag, ']');
    if (!rb || rb[1] != ':') return MR60_EVT_NONE;
    const char *colon_in_tag = (const char *)memchr(tag, ':', (size_t)(rb - tag));
    size_t tag_len = colon_in_tag ? (size_t)(colon_in_tag - tag) : (size_t)(rb - tag);
    const char *body = rb + 2;
    while (*body == ' ' || *body == '\t') body++;

    s->log_lines++;
    if (s->proto == MR60_PROTO_NONE) {
        s->proto = MR60_PROTO_ESPHOME_LOG;
    }

    /* 1. binary_sensor: 'Person Information' / 'Falling Information': Sending [initial] state ON|OFF */
    if (tag_len == 13 && memcmp(tag, "binary_sensor", 13) == 0) {
        const char *q1 = strchr(body, '\'');
        const char *q2 = q1 ? strchr(q1 + 1, '\'') : NULL;
        if (q1 && q2 && q2 > q1 + 1) {
            const char *name = q1 + 1;
            size_t nlen = (size_t)(q2 - name);
            const char *st = strstr(q2 + 1, "Sending state ");
            if (st) {
                st += 14;
            } else if ((st = strstr(q2 + 1, "Sending initial state ")) != NULL) {
                st += 22;
            } else if ((st = strstr(q2 + 1, "New state is ")) != NULL) {
                st += 13;
            }
            if (st) {
                while (*st == ' ') st++;
                bool val = false, ok = false;
                if ((st[0] == 'O' || st[0] == 'o') && (st[1] == 'N' || st[1] == 'n') &&
                    (st[2] == '\0' || st[2] == ' ')) {
                    val = true; ok = true;
                } else if ((st[0] == 'O' || st[0] == 'o') && (st[1] == 'F' || st[1] == 'f') &&
                           (st[2] == 'F' || st[2] == 'f') && (st[3] == '\0' || st[3] == ' ')) {
                    val = false; ok = true;
                }
                if (ok) {
                    bool matched = false;
                    if (mr60_ci_contains(name, nlen, "fall")) {
                        s->raw_fall = val ? 1 : 0;
                        s->fall = val;
                        if (s->fall && !p->prev_fall) s->fall_events++;
                        p->prev_fall = s->fall;
                        matched = true;
                    } else if (mr60_ci_contains(name, nlen, "person") ||
                               mr60_ci_contains(name, nlen, "people") ||
                               mr60_ci_contains(name, nlen, "presence") ||
                               mr60_ci_contains(name, nlen, "human") ||
                               mr60_ci_contains(name, nlen, "occupan") ||
                               mr60_ci_contains(name, nlen, "exist") ||
                               mr60_ci_contains(name, nlen, "target")) {
                        s->raw_presence = val ? 1 : 0;
                        s->presence = val;
                        matched = true;
                    }
                    if (matched) {
                        s->identified = true;
                        s->proto = MR60_PROTO_ESPHOME_LOG;
                        if (!s->fw_ver[0]) memcpy(s->fw_ver, "2.1", 4);
                        s->rad_frames++;
                        mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                        return MR60_EVT_RAD;
                    }
                }
            }
        }
        return MR60_EVT_NONE;
    }

    /* 2. bh1750.sensor: 'Seeed MR60FDA2 Illuminance': Got illuminance=14.2lx */
    if (tag_len >= 6 && memcmp(tag, "bh1750", 6) == 0) {
        const char *il = strstr(body, "illuminance=");
        if (il) {
            const char *cur = il + 12;
            float fval = 0.0f;
            if (mr60_parse_float(&cur, &fval)) {
                if (fval < 0.0f) fval = 0.0f;
                if (fval > 200000.0f) fval = 200000.0f;
                s->lux_f = fval;
                s->lux = (int32_t)(fval + 0.5f);
                s->has_lux = true;
                s->identified = true;
                s->proto = MR60_PROTO_ESPHOME_LOG;
                if (!s->fw_ver[0]) memcpy(s->fw_ver, "2.1", 4);
                p->bh1750_just_emitted = true;
                s->rad_frames++;
                mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                return MR60_EVT_RAD;
            }
        }
        return MR60_EVT_NONE;
    }

    /* 3. sensor: 'Seeed MR60FDA2 Illuminance': Sending state 14.21345 lx with 1 decimals of accuracy */
    if (tag_len == 6 && memcmp(tag, "sensor", 6) == 0) {
        const char *q1 = strchr(body, '\'');
        const char *q2 = q1 ? strchr(q1 + 1, '\'') : NULL;
        const char *st = q2 ? strstr(q2 + 1, "Sending state ") : NULL;
        if (q1 && q2 && st) {
            const char *name = q1 + 1;
            size_t nlen = (size_t)(q2 - name);
            const char *cur = st + 14;
            float fval = 0.0f;
            if (mr60_parse_float(&cur, &fval)) {
                if (mr60_ci_contains(name, nlen, "illuminance") ||
                    mr60_ci_contains(name, nlen, "light") ||
                    mr60_ci_contains(name, nlen, "lux") ||
                    (mr60_tolower(cur[0]) == 'l' && mr60_tolower(cur[1]) == 'x') ||
                    (mr60_tolower(cur[0]) == 'l' && mr60_tolower(cur[1]) == 'u' && mr60_tolower(cur[2]) == 'x')) {
                    if (fval < 0.0f) fval = 0.0f;
                    if (fval > 200000.0f) fval = 200000.0f;
                    s->lux_f = fval;
                    s->lux = (int32_t)(fval + 0.5f);
                    s->has_lux = true;
                    s->identified = true;
                    s->proto = MR60_PROTO_ESPHOME_LOG;
                    if (!s->fw_ver[0]) memcpy(s->fw_ver, "2.1", 4);
                    if (p->bh1750_just_emitted) {
                        /* Already emitted MR60_EVT_RAD for this exact BH1750 measurement */
                        p->bh1750_just_emitted = false;
                        return MR60_EVT_NONE;
                    }
                    s->rad_frames++;
                    mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                    return MR60_EVT_RAD;
                }
                if (mr60_ci_contains(name, nlen, "distance")) {
                    float cm = fval;
                    if (cur[0] == 'm' && cur[1] != 'm') cm = fval * 100.0f;
                    else if (cur[0] == 'm' && cur[1] == 'm') cm = fval * 0.1f;
                    s->dist_cm = MR60_Clamp((int32_t)(cm + 0.5f), 0, 10000);
                    s->has_range_vel = true;
                    s->identified = true;
                    s->rad_frames++;
                    mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                    return MR60_EVT_RAD;
                }
                if (mr60_ci_contains(name, nlen, "speed") || mr60_ci_contains(name, nlen, "velocity")) {
                    float cms = fval;
                    if (cur[0] == 'm' && cur[1] == '/') cms = fval * 100.0f;
                    s->vel_cms = MR60_Clamp((int32_t)(cms >= 0.0f ? cms + 0.5f : cms - 0.5f), -5000, 5000);
                    s->has_range_vel = true;
                    s->identified = true;
                    s->rad_frames++;
                    mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                    return MR60_EVT_RAD;
                }
                if (mr60_ci_contains(name, nlen, "energy")) {
                    s->energy = MR60_Clamp((int32_t)(fval + 0.5f), 0, 100000);
                    s->identified = true;
                    s->rad_frames++;
                    mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                    return MR60_EVT_RAD;
                }
            }
        }
        return MR60_EVT_NONE;
    }

    /* 4. seeed_mr60fda2: parameters & component banner */
    if (tag_len == 14 && memcmp(tag, "seeed_mr60fda2", 14) == 0) {
        memcpy(s->model, "MR60FDA2", 9);
        if (!s->fw_ver[0]) memcpy(s->fw_ver, "2.1", 4);
        s->identified = true;
        s->proto = MR60_PROTO_ESPHOME_LOG;

        const char *mh = strstr(body, "Mounting height:");
        if (mh) {
            const char *cur = mh + 16;
            float h_m = 0.0f;
            if (mr60_parse_float(&cur, &h_m)) {
                s->install_height_cm = MR60_Clamp((int32_t)(h_m * 100.0f + 0.5f), 0, 1000);
            }
            const char *ht = strstr(body, "Height threshold:");
            if (ht) {
                cur = ht + 17;
                float t_m = 0.0f;
                if (mr60_parse_float(&cur, &t_m)) {
                    s->height_threshold_cm = MR60_Clamp((int32_t)(t_m * 100.0f + 0.5f), 0, 1000);
                }
            }
            const char *se = strstr(body, "Sensitivity:");
            if (se) {
                cur = se + 12;
                int32_t sv = 0;
                if (mr60_parse_num(&cur, &sv) && sv > 0) {
                    s->sensitivity = mr60_map_sensitivity_raw((uint32_t)sv, &s->raw_sensitivity);
                }
            }
            s->rad_frames++;
            mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
            return MR60_EVT_RAD;
        }
        if (strstr(body, "MR60FDA2")) {
            s->id_frames++;
            mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
            return MR60_EVT_ID;
        }
        return MR60_EVT_NONE;
    }

    /* 5. select: 'Set Install Height' / 'Set Height Threshold' / 'Set Sensitivity' */
    if (tag_len == 6 && memcmp(tag, "select", 6) == 0) {
        const char *q1 = strchr(body, '\'');
        const char *q2 = q1 ? strchr(q1 + 1, '\'') : NULL;
        const char *st = q2 ? strstr(q2 + 1, "Sending state ") : NULL;
        if (q1 && q2 && st) {
            const char *name = q1 + 1;
            size_t nlen = (size_t)(q2 - name);
            const char *cur = st + 14;
            float fval = 0.0f;
            if (mr60_parse_float(&cur, &fval)) {
                bool matched = false;
                if (mr60_ci_contains(name, nlen, "install height") || mr60_ci_contains(name, nlen, "install_height")) {
                    s->install_height_cm = MR60_Clamp((int32_t)(fval * 100.0f + 0.5f), 0, 1000);
                    matched = true;
                } else if (mr60_ci_contains(name, nlen, "height threshold") || mr60_ci_contains(name, nlen, "height_threshold")) {
                    s->height_threshold_cm = MR60_Clamp((int32_t)(fval * 100.0f + 0.5f), 0, 1000);
                    matched = true;
                } else if (mr60_ci_contains(name, nlen, "sensitivity")) {
                    uint32_t sv = (uint32_t)(fval + 0.5f);
                    if (sv > 0) s->sensitivity = mr60_map_sensitivity_raw(sv, &s->raw_sensitivity);
                    matched = true;
                }
                if (matched) {
                    s->identified = true;
                    s->proto = MR60_PROTO_ESPHOME_LOG;
                    s->id_frames++;
                    mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                    return MR60_EVT_ID;
                }
            }
        }
        return MR60_EVT_NONE;
    }

    /* 6. app / wifi metadata: firmware version, hostname, IP address */
    if ((tag_len == 3 && memcmp(tag, "app", 3) == 0) ||
        (tag_len >= 4 && memcmp(tag, "wifi", 4) == 0)) {
        const char *pj = strstr(body, "Project ");
        if (pj) {
            if (mr60_ci_contains(pj, strlen(pj), "mr60fda2")) {
                memcpy(s->model, "MR60FDA2", 9);
            }
            const char *ver = strstr(pj, "version ");
            if (ver) {
                ver += 8;
                const char *end = strchr(ver, ' ');
                mr60_copy_token(s->fw_ver, sizeof(s->fw_ver), ver, end ? (size_t)(end - ver) : strlen(ver));
            }
            s->identified = true;
            s->id_frames++;
            mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
            return MR60_EVT_ID;
        }
        const char *ev = strstr(body, "ESPHome version ");
        if (ev) {
            ev += 16;
            const char *end = strchr(ev, ' ');
            if (!s->fw_ver[0]) {
                mr60_copy_token(s->fw_ver, sizeof(s->fw_ver), ev, end ? (size_t)(end - ev) : strlen(ev));
            }
            s->identified = true;
            s->id_frames++;
            mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
            return MR60_EVT_ID;
        }
        const char *hn = strstr(body, "Hostname: '");
        if (hn) {
            hn += 11;
            const char *q = strchr(hn, '\'');
            if (q) mr60_copy_token(s->node_name, sizeof(s->node_name), hn, (size_t)(q - hn));
        }
        const char *ip = strstr(body, "IP Address:");
        if (!ip) ip = strstr(body, "IP:");
        if (ip) {
            const char *col = strchr(ip, ':');
            if (col && mr60_extract_ipv4(col + 1, s->node_ip, sizeof(s->node_ip))) {
                s->id_frames++;
                mr60_copy_token(p->last_raw, sizeof(p->last_raw), hdr, strlen(hdr));
                return MR60_EVT_ID;
            }
        }
    }

    return MR60_EVT_NONE;
}

/* Process one complete NUL-terminated line (without CR/LF). */
static inline mr60_event_t mr60_parse_line(mr60_parser_t *p, mr60_sample_t *s, const char *raw)
{
    if (!p || !s || !raw) return MR60_EVT_NONE;

    /* Strip ANSI SGR escapes in case mr60_parse_line is called directly on raw log text */
    char clean[MR60_LINE_MAX];
    mr60_copy_token(clean, sizeof(clean), raw, strlen(raw));
    const char *str = clean;
    while (*str == ' ' || *str == '\t') str++;
    if (*str == '\0') return MR60_EVT_NONE;

    /* Recover valid @ID, / $RAD, / ESPHome [L][tag:nnn]: even after short hotplug prefix noise */
    const char *start = NULL;
    bool is_esphome = false;
    for (const char *q = str; *q && (q - str) <= 32; q++) {
        if ((q[0] == '$' && q[1] == 'R' && q[2] == 'A' && q[3] == 'D' && q[4] == ',') ||
            (q[0] == '@' && q[1] == 'I' && q[2] == 'D' && q[3] == ',')) {
            start = q;
            break;
        }
        if (mr60_is_esphome_hdr(q)) {
            start = q;
            is_esphome = true;
            break;
        }
    }
    if (!start) {
        s->bad_lines++;
        return MR60_EVT_NONE;
    }

    if (is_esphome) {
        return mr60_parse_esphome_line(p, s, start);
    }

    if (start[0] == '@' && start[1] == 'I' && start[2] == 'D' && start[3] == ',') {
        const char *m = start + 4;
        const char *comma = strchr(m, ',');
        if (comma) {
            if ((size_t)(comma - m) == 0) {
                s->bad_lines++;
                return MR60_EVT_NONE;
            }
            mr60_copy_token(s->model, sizeof(s->model), m, (size_t)(comma - m));
            const char *fw = comma + 1;
            const char *end = strchr(fw, ',');
            size_t fw_len = end ? (size_t)(end - fw) : strlen(fw);
            mr60_copy_token(s->fw_ver, sizeof(s->fw_ver), fw, fw_len);
        } else {
            size_t mlen = strlen(m);
            if (mlen == 0) {
                s->bad_lines++;
                return MR60_EVT_NONE;
            }
            mr60_copy_token(s->model, sizeof(s->model), m, mlen);
        }
        if (s->model[0] == '\0') {
            s->bad_lines++;
            return MR60_EVT_NONE;
        }
        s->identified = true;
        s->proto = MR60_PROTO_CUSTOM_RAD;
        s->id_frames++;
        mr60_copy_token(p->last_raw, sizeof(p->last_raw), start, strlen(start));
        return MR60_EVT_ID;
    }

    if (start[0] == '$' && start[1] == 'R' && start[2] == 'A' && start[3] == 'D' && start[4] == ',') {
        const char *cur = start + 5;
        int32_t vals[8] = {0};
        int nvals = 0;
        while (nvals < 8) {
            if (!mr60_parse_num(&cur, &vals[nvals])) {
                s->bad_lines++;
                return MR60_EVT_NONE;
            }
            nvals++;
            if (*cur == '\0') break;
            if (*cur == ',') {
                cur++;
                continue;
            }
            s->bad_lines++;
            return MR60_EVT_NONE;
        }
        if (nvals < 4) {
            s->bad_lines++;
            return MR60_EVT_NONE;
        }

        s->proto        = MR60_PROTO_CUSTOM_RAD;
        s->has_range_vel = true;
        s->raw_presence = vals[0];
        s->raw_fall     = vals[1];
        s->presence     = (vals[0] > 0);
        s->fall         = (vals[1] > 0);
        s->dist_cm      = MR60_Clamp(vals[2], 0, 10000);
        s->vel_cms      = MR60_Clamp(vals[3], -5000, 5000);
        if (nvals >= 5) s->energy = MR60_Clamp(vals[4], 0, 100000);
        if (nvals >= 6) {
            s->lux     = MR60_Clamp(vals[5], 0, 200000);
            s->lux_f   = (float)s->lux;
            s->has_lux = true;
        }

        if (s->fall && !p->prev_fall) {
            s->fall_events++;
        }
        p->prev_fall = s->fall;
        s->rad_frames++;
        mr60_copy_token(p->last_raw, sizeof(p->last_raw), start, strlen(start));
        return MR60_EVT_RAD;
    }

    s->bad_lines++;
    return MR60_EVT_NONE;
}

/* ── Direct Seeed MR60FDA2 Binary UART Frame Helpers (0x01 SOF) ─────────── */

static inline uint8_t mr60_bin_cksum(const uint8_t *data, size_t len)
{
    uint8_t c = 0;
    for (size_t i = 0; i < len; i++) c ^= data[i];
    return (uint8_t)(~c);
}

/* Build 8-byte "Get Radar Parameters" command for direct MR60FDA2 binary UART */
static inline size_t mr60_build_get_params_cmd(uint8_t out[8])
{
    static const uint8_t cmd[8] = { 0x01, 0x00, 0x00, 0x00, 0x00, 0x0E, 0x06, 0xF6 };
    memcpy(out, cmd, 8);
    return 8;
}

static inline mr60_event_t mr60_process_bin_frame(mr60_parser_t *p, mr60_sample_t *s)
{
    uint16_t ftype = (uint16_t)((p->bin_buf[5] << 8) | p->bin_buf[6]);
    uint8_t dlen = p->bin_data_len;
    const uint8_t *d = &p->bin_buf[8];

    s->identified = true;
    s->proto = MR60_PROTO_SEEED_BIN;
    memcpy(s->model, "MR60FDA2", 9);
    if (!s->fw_ver[0]) memcpy(s->fw_ver, "BIN", 4);

    if (ftype == 0x0E02 && dlen >= 1) { /* IS_FALL_TYPE_BUFFER */
        bool val = (d[0] != 0);
        s->raw_fall = val ? 1 : 0;
        s->fall = val;
        if (s->fall && !p->prev_fall) s->fall_events++;
        p->prev_fall = s->fall;
        s->rad_frames++;
        snprintf(p->last_raw, sizeof(p->last_raw), "[BIN 0x0E02] Fall: %s", val ? "ON" : "OFF");
        return MR60_EVT_RAD;
    }
    if (ftype == 0x0F09 && dlen >= 1) { /* PEOPLE_EXIST_TYPE_BUFFER */
        bool val = (d[0] != 0);
        s->raw_presence = val ? 1 : 0;
        s->presence = val;
        s->rad_frames++;
        snprintf(p->last_raw, sizeof(p->last_raw), "[BIN 0x0F09] Person: %s", val ? "ON" : "OFF");
        return MR60_EVT_RAD;
    }
    if (ftype == 0x0E06 && dlen >= 12) { /* RESULT_PARAMETERS */
        float h_m = 0.0f, t_m = 0.0f;
        uint32_t sv = (uint32_t)d[8] | ((uint32_t)d[9] << 8) | ((uint32_t)d[10] << 16) | ((uint32_t)d[11] << 24);
        memcpy(&h_m, &d[0], 4);
        memcpy(&t_m, &d[4], 4);
        if (h_m >= 0.0f && h_m <= 10.0f) s->install_height_cm = (int32_t)(h_m * 100.0f + 0.5f);
        if (t_m >= 0.0f && t_m <= 10.0f) s->height_threshold_cm = (int32_t)(t_m * 100.0f + 0.5f);
        if (sv > 0) s->sensitivity = mr60_map_sensitivity_raw(sv, &s->raw_sensitivity);
        s->rad_frames++;
        snprintf(p->last_raw, sizeof(p->last_raw), "[BIN 0x0E06] H=%ldcm Thr=%ldcm Sens=%u",
                 (long)s->install_height_cm, (long)s->height_threshold_cm, (unsigned)s->sensitivity);
        return MR60_EVT_RAD;
    }
    if (ftype == 0x0E04 || ftype == 0x0E08 || ftype == 0x0E0A) {
        s->id_frames++;
        snprintf(p->last_raw, sizeof(p->last_raw), "[BIN 0x%04X] Ack=%u", (unsigned)ftype, dlen ? d[0] : 0);
        return MR60_EVT_ID;
    }
    return MR60_EVT_NONE;
}

static inline mr60_event_t mr60_feed_ascii_byte(mr60_parser_t *p, mr60_sample_t *s, uint8_t ch)
{
    if (ch == '\r' || ch == '\n') {
        p->ansi_state = 0;
        if (p->overflow) {
            p->overflow = false;
            p->len = 0;
            s->bad_lines++;
            return MR60_EVT_NONE;
        }
        if (p->len == 0) return MR60_EVT_NONE;
        p->line[p->len] = '\0';
        p->len = 0;
        return mr60_parse_line(p, s, p->line);
    }

    /* Strip ANSI CSI escape sequences (\x1b[0;36m ... \x1b[0m) before line buffer cap */
    if (p->ansi_state == 1) {
        p->ansi_state = (ch == '[') ? 2 : 0;
        return MR60_EVT_NONE;
    }
    if (p->ansi_state == 2) {
        if (ch >= 0x40 && ch <= 0x7E) p->ansi_state = 0;
        return MR60_EVT_NONE;
    }
    if (ch == 0x1B) {
        p->ansi_state = 1;
        return MR60_EVT_NONE;
    }

    if (p->overflow) return MR60_EVT_NONE;
    if (ch == '\0') return MR60_EVT_NONE;
    if (p->len + 1 >= MR60_LINE_MAX) {
        p->overflow = true;
        p->len = 0;
        return MR60_EVT_NONE;
    }
    p->line[p->len++] = (char)ch;
    return MR60_EVT_NONE;
}

/* Feed one byte into the streaming parser (auto-detects ESPHome logs, Seeed binary UART, and $RAD). */
static inline mr60_event_t mr60_parser_feed_byte(mr60_parser_t *p, mr60_sample_t *s, uint8_t ch)
{
    if (!p || !s) return MR60_EVT_NONE;

    if (p->bin_pos > 0) {
        p->bin_buf[p->bin_pos++] = ch;
        bool valid = true;
        if (p->bin_pos == 4 && ch != 0x00) {
            valid = false; /* Length MSB must be 0x00 */
        } else if (p->bin_pos == 5) {
            if (ch == 0 || ch > 28) valid = false;
            else p->bin_data_len = ch;
        } else if (p->bin_pos == 7) {
            uint16_t ft = (uint16_t)((p->bin_buf[5] << 8) | p->bin_buf[6]);
            if (ft != 0x0E02 && ft != 0x0F09 && ft != 0x0E04 &&
                ft != 0x0E06 && ft != 0x0E08 && ft != 0x0E0A) {
                valid = false;
            }
        } else if (p->bin_pos == 8) {
            if (mr60_bin_cksum(p->bin_buf, 7) != ch) valid = false;
        } else if (p->bin_pos == (uint8_t)(9 + p->bin_data_len)) {
            uint8_t exp_ck = mr60_bin_cksum(&p->bin_buf[8], p->bin_data_len);
            p->bin_pos = 0;
            if (exp_ck == ch) {
                return mr60_process_bin_frame(p, s);
            }
            s->bad_lines++;
            return MR60_EVT_NONE;
        }

        if (!valid) {
            /* Replay buffered bytes (after stray 0x01 noise) into ASCII line parser */
            uint8_t saved_n = p->bin_pos;
            uint8_t saved[40];
            memcpy(saved, p->bin_buf, saved_n);
            p->bin_pos = 0;
            mr60_event_t last_ev = MR60_EVT_NONE;
            for (uint8_t i = 1; i < saved_n; i++) {
                mr60_event_t ev = mr60_feed_ascii_byte(p, s, saved[i]);
                if (ev != MR60_EVT_NONE) last_ev = ev;
            }
            return last_ev;
        }
        return MR60_EVT_NONE;
    }

    if (p->len == 0 && !p->overflow && p->ansi_state == 0 && ch == 0x01) {
        p->bin_buf[0] = 0x01;
        p->bin_pos = 1;
        p->bin_data_len = 0;
        return MR60_EVT_NONE;
    }

    return mr60_feed_ascii_byte(p, s, ch);
}

/* ── ESPHome Native API (TCP :6053 Plaintext Protobuf) Codec ────────────── */

static inline size_t mr60_pb_put_varint(uint8_t *dst, uint32_t v)
{
    size_t n = 0;
    do {
        uint8_t b = (uint8_t)(v & 0x7Fu);
        v >>= 7;
        if (v) b |= 0x80u;
        dst[n++] = b;
    } while (v);
    return n;
}

static inline bool mr60_pb_get_varint(const uint8_t *buf, size_t len, size_t *pos, uint64_t *out)
{
    uint64_t val = 0;
    uint8_t shift = 0;
    while (*pos < len && shift < 64) {
        uint8_t b = buf[(*pos)++];
        val |= ((uint64_t)(b & 0x7Fu)) << shift;
        if (!(b & 0x80u)) {
            *out = val;
            return true;
        }
        shift += 7;
    }
    return false;
}

static inline size_t mr60_api_wrap_frame(uint8_t *out, size_t cap, uint32_t msg_type,
                                         const uint8_t *body, size_t body_len)
{
    uint8_t hdr[12];
    size_t hlen = 0;
    hdr[hlen++] = 0x00; /* Plaintext indicator */
    hlen += mr60_pb_put_varint(hdr + hlen, (uint32_t)body_len);
    hlen += mr60_pb_put_varint(hdr + hlen, msg_type);
    if (hlen + body_len > cap) return 0;
    memcpy(out, hdr, hlen);
    if (body_len && body) memcpy(out + hlen, body, body_len);
    return hlen + body_len;
}

/* Msg 1: HelloRequest (client_info="MR60FDA2-P4", api_version=1.10) */
static inline size_t mr60_api_build_hello(uint8_t *out, size_t cap, const char *client_info)
{
    const char *ci = (client_info && client_info[0]) ? client_info : "MR60FDA2-P4";
    size_t slen = strlen(ci);
    if (slen > 48) slen = 48;
    uint8_t body[64];
    size_t n = 0;
    body[n++] = 0x0A; /* field 1 (string) */
    n += mr60_pb_put_varint(body + n, (uint32_t)slen);
    memcpy(body + n, ci, slen);
    n += slen;
    body[n++] = 0x10; body[n++] = 1;  /* field 2: api_version_major = 1 */
    body[n++] = 0x18; body[n++] = 10; /* field 3: api_version_minor = 10 */
    return mr60_api_wrap_frame(out, cap, 1, body, n);
}

/* Msg 3: ConnectRequest (optional password; "" for factory MR60FDA2 V2.1) */
static inline size_t mr60_api_build_connect(uint8_t *out, size_t cap, const char *password)
{
    uint8_t body[64];
    size_t n = 0;
    if (password && password[0]) {
        size_t plen = strlen(password);
        if (plen > 48) plen = 48;
        body[n++] = 0x0A;
        n += mr60_pb_put_varint(body + n, (uint32_t)plen);
        memcpy(body + n, password, plen);
        n += plen;
    }
    return mr60_api_wrap_frame(out, cap, 3, body, n);
}

/* Msg 9 + Msg 11: DeviceInfoRequest + ListEntitiesRequest */
static inline size_t mr60_api_build_query_entities(uint8_t *out, size_t cap)
{
    size_t n = mr60_api_wrap_frame(out, cap, 9, NULL, 0);
    if (!n) return 0;
    size_t n2 = mr60_api_wrap_frame(out + n, cap - n, 11, NULL, 0);
    return n2 ? (n + n2) : 0;
}

/* Msg 20 + Msg 28: SubscribeStatesRequest + SubscribeLogsRequest(DEBUG) */
static inline size_t mr60_api_build_subscribe(uint8_t *out, size_t cap, bool with_logs)
{
    size_t n = mr60_api_wrap_frame(out, cap, 20, NULL, 0);
    if (!n || !with_logs) return n;
    uint8_t lbody[4] = { 0x08, 0x05, 0x10, 0x00 }; /* level=5 (DEBUG), dump_config=false */
    size_t n2 = mr60_api_wrap_frame(out + n, cap - n, 28, lbody, sizeof(lbody));
    return n2 ? (n + n2) : n;
}

static inline size_t mr60_api_build_ping_req(uint8_t *out, size_t cap)
{
    return mr60_api_wrap_frame(out, cap, 7, NULL, 0);
}

static inline size_t mr60_api_build_ping_resp(uint8_t *out, size_t cap)
{
    return mr60_api_wrap_frame(out, cap, 8, NULL, 0);
}

/* Msg 62: ButtonCommandRequest (e.g. key_btn_get_params) */
static inline size_t mr60_api_build_button_cmd(uint8_t *out, size_t cap, uint32_t key)
{
    if (!key) return 0;
    uint8_t body[5] = {
        0x0D, /* field 1 fixed32 */
        (uint8_t)(key & 0xFF), (uint8_t)((key >> 8) & 0xFF),
        (uint8_t)((key >> 16) & 0xFF), (uint8_t)((key >> 24) & 0xFF)
    };
    return mr60_api_wrap_frame(out, cap, 62, body, sizeof(body));
}

static inline mr60_event_t mr60_api_handle_packet(mr60_esphome_api_t *api, mr60_parser_t *p,
                                                  mr60_sample_t *s, uint32_t msg_type,
                                                  const uint8_t *buf, size_t len)
{
    if (msg_type == 7) { /* PingRequest */
        api->ping_reply_pending = true;
        return MR60_EVT_NONE;
    }
    if (msg_type == 5) { /* DisconnectRequest */
        api->disconnect_req = true;
        return MR60_EVT_NONE;
    }
    if (msg_type == 19) { /* ListEntitiesDoneResponse */
        api->entities_done = true;
        return MR60_EVT_NONE;
    }

    uint32_t f_u32_1 = 0; /* field 1 fixed32 (key in *StateResponse) */
    uint32_t f_u32_2 = 0; /* field 2 fixed32/float (key in ListEntities*, float state in SensorState) */
    bool     f_bool2 = false;
    bool     f_bool3 = false;
    bool     f_invalid_pw = false;
    float    f_float2 = 0.0f;
    char     s1[64] = {0}; /* field 1 string (object_id / password) */
    char     s2[64] = {0}; /* field 2 string (name / state) */
    char     s3[64] = {0}; /* field 3 string (entity name / server_info / log msg) */
    char     s4[32] = {0}; /* field 4 string (esphome_version / node name) */
    char     s6[24] = {0}; /* field 6 string (unit_of_measurement / model) */
    char     s8[40] = {0}; /* field 8 string (project_name) */
    char     s9[16] = {0}; /* field 9 string (project_version) */
    char     log_msg[MR60_LINE_MAX] = {0};

    size_t pos = 0;
    while (pos < len) {
        uint64_t tag = 0;
        if (!mr60_pb_get_varint(buf, len, &pos, &tag)) break;
        uint32_t fno = (uint32_t)(tag >> 3);
        uint32_t wt  = (uint32_t)(tag & 0x07u);

        if (wt == 0) { /* varint */
            uint64_t v = 0;
            if (!mr60_pb_get_varint(buf, len, &pos, &v)) break;
            if (msg_type == 4 && fno == 1) f_invalid_pw = (v != 0);
            if (fno == 2) f_bool2 = (v != 0);
            if (fno == 3) f_bool3 = (v != 0);
        } else if (wt == 1) { /* 64-bit */
            if (pos + 8 > len) break;
            pos += 8;
        } else if (wt == 2) { /* length-delimited */
            uint64_t sl = 0;
            if (!mr60_pb_get_varint(buf, len, &pos, &sl) || pos + sl > len) break;
            const char *sp = (const char *)(buf + pos);
            size_t n = (size_t)sl;
            if (msg_type == 29 && fno == 3) {
                mr60_copy_token(log_msg, sizeof(log_msg), sp, n);
            } else if (fno == 1) mr60_copy_token(s1, sizeof(s1), sp, n);
            else if (fno == 2)   mr60_copy_token(s2, sizeof(s2), sp, n);
            else if (fno == 3)   mr60_copy_token(s3, sizeof(s3), sp, n);
            else if (fno == 4)   mr60_copy_token(s4, sizeof(s4), sp, n);
            else if (fno == 6)   mr60_copy_token(s6, sizeof(s6), sp, n);
            else if (fno == 8)   mr60_copy_token(s8, sizeof(s8), sp, n);
            else if (fno == 9)   mr60_copy_token(s9, sizeof(s9), sp, n);
            pos += n;
        } else if (wt == 5) { /* 32-bit (fixed32 / float) */
            if (pos + 4 > len) break;
            uint32_t u32 = (uint32_t)buf[pos] | ((uint32_t)buf[pos + 1] << 8) |
                           ((uint32_t)buf[pos + 2] << 16) | ((uint32_t)buf[pos + 3] << 24);
            if (fno == 1) f_u32_1 = u32;
            if (fno == 2) {
                f_u32_2 = u32;
                memcpy(&f_float2, &u32, 4);
            }
            pos += 4;
        } else {
            break;
        }
    }

    if (msg_type == 2) { /* HelloResponse */
        api->hello_ok = true;
        if (s4[0]) mr60_copy_token(s->node_name, sizeof(s->node_name), s4, strlen(s4));
        return MR60_EVT_NONE;
    }
    if (msg_type == 4) { /* ConnectResponse */
        api->auth_ok = !f_invalid_pw;
        return MR60_EVT_NONE;
    }
    if (msg_type == 10) { /* DeviceInfoResponse */
        if (s2[0]) mr60_copy_token(s->node_name, sizeof(s->node_name), s2, strlen(s2));
        if (mr60_ci_contains(s8, strlen(s8), "mr60fda2") ||
            mr60_ci_contains(s2, strlen(s2), "mr60fda2")) {
            memcpy(s->model, "MR60FDA2", 9);
        }
        if (s9[0])      mr60_copy_token(s->fw_ver, sizeof(s->fw_ver), s9, strlen(s9));
        else if (s4[0]) mr60_copy_token(s->fw_ver, sizeof(s->fw_ver), s4, strlen(s4));
        s->identified = true;
        s->proto = MR60_PROTO_ESPHOME_API;
        s->id_frames++;
        if (p) snprintf(p->last_raw, sizeof(p->last_raw), "[API] %s (%s v%s)",
                        s->node_name[0] ? s->node_name : "ESPHome", s->model, s->fw_ver);
        return MR60_EVT_ID;
    }

    /* Entity Discovery: 12=BinarySensor, 16=Sensor, 52=Select, 61=Button (fixed32 key = field 2) */
    if (msg_type == 12 && f_u32_2 != 0) {
        const char *label = s3[0] ? s3 : s1;
        size_t ll = strlen(label);
        if (mr60_ci_contains(label, ll, "fall")) {
            api->key_fall = f_u32_2;
        } else if (mr60_ci_contains(label, ll, "person") ||
                   mr60_ci_contains(label, ll, "people") ||
                   mr60_ci_contains(label, ll, "presence") ||
                   mr60_ci_contains(label, ll, "human") ||
                   mr60_ci_contains(label, ll, "occupan") ||
                   mr60_ci_contains(label, ll, "exist")) {
            api->key_presence = f_u32_2;
        }
        return MR60_EVT_NONE;
    }
    if (msg_type == 16 && f_u32_2 != 0) {
        const char *label = s3[0] ? s3 : s1;
        size_t ll = strlen(label);
        if (mr60_ci_contains(label, ll, "illuminance") ||
            mr60_ci_contains(label, ll, "light") ||
            mr60_ci_contains(s6, strlen(s6), "lx") ||
            mr60_ci_contains(s6, strlen(s6), "lux")) {
            api->key_lux = f_u32_2;
        } else if (mr60_ci_contains(label, ll, "distance")) {
            api->key_dist = f_u32_2;
        } else if (mr60_ci_contains(label, ll, "speed") || mr60_ci_contains(label, ll, "velocity")) {
            api->key_speed = f_u32_2;
        } else if (mr60_ci_contains(label, ll, "energy")) {
            api->key_energy = f_u32_2;
        }
        return MR60_EVT_NONE;
    }
    if (msg_type == 52 && f_u32_2 != 0) {
        const char *label = s3[0] ? s3 : s1;
        size_t ll = strlen(label);
        if (mr60_ci_contains(label, ll, "install") && mr60_ci_contains(label, ll, "height")) {
            api->key_install_height = f_u32_2;
        } else if (mr60_ci_contains(label, ll, "threshold")) {
            api->key_height_threshold = f_u32_2;
        } else if (mr60_ci_contains(label, ll, "sensitivity")) {
            api->key_sensitivity = f_u32_2;
        }
        return MR60_EVT_NONE;
    }
    if (msg_type == 61 && f_u32_2 != 0) {
        const char *label = s3[0] ? s3 : s1;
        size_t ll = strlen(label);
        if (mr60_ci_contains(label, ll, "parameter")) {
            api->key_btn_get_params = f_u32_2;
        } else if (mr60_ci_contains(label, ll, "reset")) {
            api->key_btn_reset = f_u32_2;
        }
        return MR60_EVT_NONE;
    }

    /* State Updates: 21=BinarySensorState, 25=SensorState, 53=SelectState (fixed32 key = field 1) */
    uint32_t f_key = f_u32_1;
    if (msg_type == 21 && !f_bool3 && f_key != 0) { /* BinarySensorStateResponse */
        bool matched = false;
        if (f_key == api->key_presence) {
            s->presence = f_bool2;
            s->raw_presence = f_bool2 ? 1 : 0;
            if (p) snprintf(p->last_raw, sizeof(p->last_raw), "[API] Person Information: %s",
                            f_bool2 ? "ON" : "OFF");
            matched = true;
        } else if (f_key == api->key_fall) {
            s->fall = f_bool2;
            s->raw_fall = f_bool2 ? 1 : 0;
            if (s->fall && p && !p->prev_fall) s->fall_events++;
            if (p) {
                p->prev_fall = s->fall;
                snprintf(p->last_raw, sizeof(p->last_raw), "[API] Falling Information: %s",
                         f_bool2 ? "ON" : "OFF");
            }
            matched = true;
        }
        if (matched) {
            s->identified = true;
            s->proto = MR60_PROTO_ESPHOME_API;
            s->rad_frames++;
            return MR60_EVT_RAD;
        }
        return MR60_EVT_NONE;
    }

    if (msg_type == 25 && !f_bool3 && f_key != 0 && !(f_float2 != f_float2)) { /* SensorStateResponse (!NaN) */
        if (f_key == api->key_lux) {
            float v = f_float2 < 0.0f ? 0.0f : (f_float2 > 200000.0f ? 200000.0f : f_float2);
            s->lux_f = v;
            s->lux = (int32_t)(v + 0.5f);
            s->has_lux = true;
            s->identified = true;
            s->proto = MR60_PROTO_ESPHOME_API;
            s->rad_frames++;
            if (p) snprintf(p->last_raw, sizeof(p->last_raw), "[API] Illuminance: %.1f lx", v);
            return MR60_EVT_RAD;
        }
        if (f_key == api->key_dist) {
            s->dist_cm = MR60_Clamp((int32_t)(f_float2 + 0.5f), 0, 10000);
            s->has_range_vel = true;
            s->proto = MR60_PROTO_ESPHOME_API;
            s->rad_frames++;
            return MR60_EVT_RAD;
        }
        if (f_key == api->key_speed) {
            s->vel_cms = MR60_Clamp((int32_t)(f_float2 >= 0 ? f_float2 + 0.5f : f_float2 - 0.5f), -5000, 5000);
            s->has_range_vel = true;
            s->proto = MR60_PROTO_ESPHOME_API;
            s->rad_frames++;
            return MR60_EVT_RAD;
        }
        if (f_key == api->key_energy) {
            s->energy = MR60_Clamp((int32_t)(f_float2 + 0.5f), 0, 100000);
            s->proto = MR60_PROTO_ESPHOME_API;
            s->rad_frames++;
            return MR60_EVT_RAD;
        }
        return MR60_EVT_NONE;
    }

    if (msg_type == 53 && !f_bool3 && f_key != 0 && s2[0]) { /* SelectStateResponse */
        const char *cur = s2;
        float fv = 0.0f;
        if (mr60_parse_float(&cur, &fv)) {
            bool matched = false;
            if (f_key == api->key_install_height) {
                s->install_height_cm = MR60_Clamp((int32_t)(fv * 100.0f + 0.5f), 0, 1000);
                matched = true;
            } else if (f_key == api->key_height_threshold) {
                s->height_threshold_cm = MR60_Clamp((int32_t)(fv * 100.0f + 0.5f), 0, 1000);
                matched = true;
            } else if (f_key == api->key_sensitivity) {
                uint32_t sv = (uint32_t)(fv + 0.5f);
                if (sv > 0) s->sensitivity = mr60_map_sensitivity_raw(sv, &s->raw_sensitivity);
                matched = true;
            }
            if (matched) {
                s->identified = true;
                s->proto = MR60_PROTO_ESPHOME_API;
                s->id_frames++;
                if (p) snprintf(p->last_raw, sizeof(p->last_raw), "[API] Select 0x%08lx = %s",
                                (unsigned long)f_key, s2);
                return MR60_EVT_ID;
            }
        }
        return MR60_EVT_NONE;
    }

    /* SubscribeLogsResponse (29): extract raw seeed_mr60fda2 Mounting height line if present */
    if (msg_type == 29 && log_msg[0]) {
        s->log_lines++;
        if (strstr(log_msg, "Mounting height:") && p) {
            mr60_event_t ev = mr60_parse_line(p, s, log_msg);
            s->proto = MR60_PROTO_ESPHOME_API;
            return ev;
        }
    }

    return MR60_EVT_NONE;
}

/* Feed one TCP byte from ESPHome Native API (:6053) into the streaming decoder. */
static inline mr60_event_t mr60_api_feed_byte(mr60_esphome_api_t *api, mr60_parser_t *p,
                                              mr60_sample_t *s, uint8_t ch)
{
    if (!api || !s) return MR60_EVT_NONE;

    if (api->rx_state == 0) {
        if (ch == 0x00) {
            api->rx_state = 1;
            api->rx_len = 0;
            api->rx_shift = 0;
        } else if (ch == 0x01) {
            api->bad_indicator = true;
        }
        return MR60_EVT_NONE;
    }
    if (api->rx_state == 1) {
        api->rx_len |= ((uint32_t)(ch & 0x7Fu)) << api->rx_shift;
        if (!(ch & 0x80u)) {
            if (api->rx_len > 65535u) {
                api->rx_state = 0;
                return MR60_EVT_NONE;
            }
            api->rx_state = 2;
            api->rx_type = 0;
            api->rx_shift = 0;
        } else {
            api->rx_shift += 7;
            if (api->rx_shift > 28) api->rx_state = 0;
        }
        return MR60_EVT_NONE;
    }
    if (api->rx_state == 2) {
        api->rx_type |= ((uint32_t)(ch & 0x7Fu)) << api->rx_shift;
        if (!(ch & 0x80u)) {
            api->rx_pos = 0;
            if (api->rx_len == 0) {
                api->rx_state = 0;
                return mr60_api_handle_packet(api, p, s, api->rx_type, api->payload, 0);
            }
            api->rx_state = 3;
        } else {
            api->rx_shift += 7;
            if (api->rx_shift > 28) api->rx_state = 0;
        }
        return MR60_EVT_NONE;
    }
    if (api->rx_state == 3) {
        if (api->rx_pos < MR60_API_PAYLOAD_MAX) {
            api->payload[api->rx_pos] = ch;
        }
        api->rx_pos++;
        if (api->rx_pos >= api->rx_len) {
            uint32_t cap_len = (api->rx_len > MR60_API_PAYLOAD_MAX) ? MR60_API_PAYLOAD_MAX : api->rx_len;
            api->rx_state = 0;
            return mr60_api_handle_packet(api, p, s, api->rx_type, api->payload, cap_len);
        }
    }
    return MR60_EVT_NONE;
}

/* Parse a USB Configuration Descriptor to locate CDC-ACM (preferred, e.g. 303a:1001 IF 0/1)
 * or USB-UART vendor bulk endpoints (CH34x, CP210x, FTDI).
 * Returns true if a usable serial bulk-IN interface was found. */
static inline bool mr60_usb_parse_config(const uint8_t *cfg, int clen,
                                         uint16_t vid, uint16_t pid,
                                         uint8_t dev_class,
                                         mr60_usb_eps_t *out)
{
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->ctrl_if = -1;
    out->data_if = -1;
    if (!cfg || clen < 9) return false;

    /* Reject hubs (0x09) and Bluetooth HCI controllers (0xE0) outright */
    if (dev_class == 0x09 || dev_class == 0xE0) return false;

    int cdc_ctrl = -1;
    int cdc_data = -1;
    uint8_t cdc_in = 0, cdc_out = 0;
    uint16_t cdc_in_mps = 0, cdc_out_mps = 0;

    int vend_if = -1;
    uint8_t vend_in = 0, vend_out = 0;
    uint16_t vend_in_mps = 0, vend_out_mps = 0;

    int cur_if = -1;
    int cur_alt = -1;
    int cur_cls = -1;

    int pos = 0;
    while (pos + 2 <= clen) {
        uint8_t dl = cfg[pos];
        uint8_t dt = cfg[pos + 1];
        if (dl < 2 || pos + dl > clen) break;

        if (dt == 4 && dl >= 9) { /* USB_B_DESCRIPTOR_TYPE_INTERFACE */
            cur_if  = cfg[pos + 2];
            cur_alt = cfg[pos + 3];
            cur_cls = cfg[pos + 5];
            int sub = cfg[pos + 6];
            int prt = cfg[pos + 7];
            /* Ignore wireless/BT HCI interfaces inside composite devices */
            if (cur_cls == 0xE0 && sub == 0x01 && prt == 0x01) {
                cur_cls = -1;
            } else if (cur_alt == 0) {
                if (cur_cls == 0x02 && cdc_ctrl < 0) {
                    cdc_ctrl = cur_if;
                } else if (cur_cls == 0x0A && cdc_data < 0) {
                    cdc_data = cur_if;
                } else if (cur_cls == 0xFF && vend_if < 0) {
                    /* On Espressif 303a:1001, IF 2 (0xFF/0xFF/0x01) is JTAG debug, NOT UART! */
                    if (!(vid == 0x303A && pid == 0x1001)) {
                        vend_if = cur_if;
                    }
                }
            }
        } else if (dt == 5 && dl >= 7 && cur_alt == 0) { /* ENDPOINT */
            uint8_t ep = cfg[pos + 2];
            uint8_t attr = cfg[pos + 3];
            uint16_t mps = (uint16_t)(cfg[pos + 4] | (cfg[pos + 5] << 8)) & 0x7FFu;
            if ((attr & 0x03) == 0x02 && (ep & 0x0F) != 0 && mps > 0) { /* Bulk */
                if (cur_cls == 0x0A && cur_if == cdc_data) {
                    if (ep & 0x80) { if (!cdc_in)  { cdc_in = ep;  cdc_in_mps = mps; } }
                    else           { if (!cdc_out) { cdc_out = ep; cdc_out_mps = mps; } }
                } else if (cur_cls == 0xFF && cur_if == vend_if) {
                    if (ep & 0x80) { if (!vend_in)  { vend_in = ep;  vend_in_mps = mps; } }
                    else           { if (!vend_out) { vend_out = ep; vend_out_mps = mps; } }
                }
            }
        }
        pos += dl;
    }

    if (cdc_data >= 0 && cdc_in != 0) {
        out->kind       = MR60_USB_CDC;
        out->ctrl_if    = (int8_t)cdc_ctrl;
        out->data_if    = (int8_t)cdc_data;
        out->ep_in      = cdc_in;
        out->ep_out     = cdc_out;
        out->ep_in_mps  = cdc_in_mps;
        out->ep_out_mps = cdc_out_mps;
        return true;
    }

    if (vend_if >= 0 && vend_in != 0) {
        if (vid == 0x1A86)      out->kind = MR60_USB_CH34X;
        else if (vid == 0x10C4) out->kind = MR60_USB_CP210X;
        else if (vid == 0x0403) out->kind = MR60_USB_FTDI;
        else                    out->kind = MR60_USB_VENDOR;
        out->ctrl_if    = -1;
        out->data_if    = (int8_t)vend_if;
        out->ep_in      = vend_in;
        out->ep_out     = vend_out;
        out->ep_in_mps  = vend_in_mps;
        out->ep_out_mps = vend_out_mps;
        return true;
    }

    return false;
}

#ifdef __cplusplus
}
#endif

#include "maix_ble.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_hosted.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "maix_ble";

/* Standard Bluetooth SIG 16-bit Service & Characteristic UUIDs */
#define UUID_SVC_GAP    0x1800
#define UUID_SVC_BAS    0x180F
#define UUID_SVC_HID    0x1812
#define UUID_SVC_MCS    0x1848
#define UUID_SVC_GMCS   0x1849
#define UUID_SVC_VCS    0x184D
#define UUID_SVC_ASCS   0x184E
#define UUID_SVC_BASS   0x184F
#define UUID_SVC_PACS   0x1850
#define UUID_SVC_CAS    0x1853
#define UUID_SVC_CSIS   0x1846

#define UUID_CHR_DEV_NAME    0x2A00
#define UUID_CHR_BAT_LEVEL   0x2A19
#define UUID_CHR_VCS_STATE   0x2B7D
#define UUID_CHR_VCS_CP      0x2B7E

/* VCS Control Point Opcodes */
#define VCS_OP_REL_VOL_DOWN  0x00
#define VCS_OP_REL_VOL_UP    0x01
#define VCS_OP_SET_ABS_VOL   0x04
#define VCS_OP_UNMUTE        0x05
#define VCS_OP_MUTE          0x06

void ble_store_config_init(void);

static SemaphoreHandle_t s_lock = NULL;
static bool s_started = false;
static uint8_t s_own_addr_type = BLE_OWN_ADDR_PUBLIC;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;

static maix_ble_status_t s_st = {
    .status = "BLE starting...",
    .battery_pct = -1,
    .vcs_volume = -1,
};

static maix_ble_dev_t s_devs[MAIX_BLE_MAX_DEVS];
static int s_dev_count = 0;

/* Discovered characteristic handles on current connection */
typedef struct {
    uint16_t svc_gap_start, svc_gap_end;
    uint16_t svc_bas_start, svc_bas_end;
    uint16_t svc_vcs_start, svc_vcs_end;
    uint16_t chr_dev_name;
    uint16_t chr_bat_level;
    uint16_t chr_vcs_state;
    uint16_t chr_vcs_cp;
    uint8_t vcs_change_cnt;
    uint8_t disc_stage;
} ble_peer_gatt_t;

static ble_peer_gatt_t s_gatt = {0};

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg);
static void start_next_chr_disc(uint16_t conn_handle);

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void format_addr(const uint8_t addr[6], char out[18])
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
             addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
}

static bool parse_addr(const char *str, uint8_t out[6])
{
    if (!str) return false;
    unsigned int b[6] = {0};
    if (sscanf(str, "%x:%x:%x:%x:%x:%x",
               &b[5], &b[4], &b[3], &b[2], &b[1], &b[0]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        out[i] = (uint8_t)(b[i] & 0xFF);
    }
    return true;
}

static bool is_le_audio_uuid16(uint16_t u)
{
    return (u == UUID_SVC_ASCS || u == UUID_SVC_BASS || u == UUID_SVC_PACS ||
            u == UUID_SVC_VCS  || u == UUID_SVC_CAS  || u == UUID_SVC_CSIS ||
            u == UUID_SVC_MCS  || u == UUID_SVC_GMCS);
}

static bool is_audio_appearance(uint16_t app)
{
    /* Bluetooth SIG Appearance: 0x0840..0x087F Generic Audio Sink/Source,
     * 0x0940..0x097F Wearable Audio Device (Earbud=0x0941, Headset=0x0942, Headphones=0x0943) */
    uint16_t cat = (uint16_t)(app >> 6);
    return (cat == 0x21 || cat == 0x22 || cat == 0x25);
}

static bool is_hid_appearance(uint16_t app)
{
    uint16_t cat = (uint16_t)(app >> 6);
    return (cat == 0x0F);
}

static const char *known_uuid16_label(uint16_t u)
{
    switch (u) {
    case UUID_SVC_GAP:  return "GAP";
    case 0x1801:        return "GATT";
    case 0x180A:        return "DevInfo";
    case UUID_SVC_BAS:  return "Battery";
    case UUID_SVC_HID:  return "HID";
    case UUID_SVC_MCS:  return "MediaCtrl";
    case UUID_SVC_GMCS: return "GenMedia";
    case UUID_SVC_VCS:  return "VolCtrl(LEA)";
    case UUID_SVC_ASCS: return "AudioStream(LEA)";
    case UUID_SVC_BASS: return "Broadcast(LEA)";
    case UUID_SVC_PACS: return "AudioCaps(LEA)";
    case UUID_SVC_CAS:  return "CommonAudio(LEA)";
    case UUID_SVC_CSIS: return "CoordSet(LEA)";
    default:            return NULL;
    }
}

static void save_last_peer_nvs(const char *addr_str, uint8_t addr_type, const char *name)
{
    nvs_handle_t h;
    if (nvs_open("maix_ble", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "addr", addr_str ? addr_str : "");
        nvs_set_u8(h, "atype", addr_type);
        nvs_set_str(h, "name", name ? name : "");
        nvs_commit(h);
        nvs_close(h);
    }
}

static int dev_sort_cmp(const void *a, const void *b)
{
    const maix_ble_dev_t *da = (const maix_ble_dev_t *)a;
    const maix_ble_dev_t *db = (const maix_ble_dev_t *)b;
    /* Prioritize LE Audio devices, then named devices, then stronger RSSI */
    if (da->is_le_audio != db->is_le_audio) return db->is_le_audio - da->is_le_audio;
    bool na = (strncmp(da->name, "BLE-", 4) != 0);
    bool nb = (strncmp(db->name, "BLE-", 4) != 0);
    if (na != nb) return nb - na;
    return (int)db->rssi - (int)da->rssi;
}

static void upsert_scanned_dev(const ble_addr_t *addr, int8_t rssi, bool connectable,
                               const uint8_t *data, uint8_t data_len)
{
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    bool fields_ok = (data && data_len > 0 && ble_hs_adv_parse_fields(&fields, data, data_len) == 0);

    bool is_lea = false;
    bool is_hid = false;
    uint16_t appearance = 0;

    if (fields_ok) {
        if (fields.appearance_is_present) {
            appearance = fields.appearance;
            if (is_audio_appearance(appearance)) is_lea = true;
            if (is_hid_appearance(appearance)) is_hid = true;
        }
        for (int i = 0; i < fields.num_uuids16; i++) {
            uint16_t u = fields.uuids16[i].value;
            if (is_le_audio_uuid16(u)) is_lea = true;
            if (u == UUID_SVC_HID) is_hid = true;
        }
        /* Also check Service Data 16-bit (AD type 0x16) for LE Audio announcements (CAS/ASCS/BASS) */
        if (fields.svc_data_uuid16 && fields.svc_data_uuid16_len >= 2) {
            uint16_t u = (uint16_t)(fields.svc_data_uuid16[0] | ((uint16_t)fields.svc_data_uuid16[1] << 8));
            if (is_le_audio_uuid16(u)) is_lea = true;
        }
    }

    char parsed_name[36] = {0};
    if (fields_ok && fields.name && fields.name_len > 0) {
        size_t n = fields.name_len < sizeof(parsed_name) - 1 ? fields.name_len : sizeof(parsed_name) - 1;
        for (size_t i = 0; i < n; i++) {
            unsigned char ch = fields.name[i];
            parsed_name[i] = (ch >= 32 && ch < 127) ? (char)ch : '?';
        }
        parsed_name[n] = '\0';
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);

    int idx = -1;
    for (int i = 0; i < s_dev_count; i++) {
        if (s_devs[i].addr_type == addr->type && memcmp(s_devs[i].addr, addr->val, 6) == 0) {
            idx = i;
            break;
        }
    }

    if (idx < 0) {
        if (s_dev_count < MAIX_BLE_MAX_DEVS) {
            idx = s_dev_count++;
            memset(&s_devs[idx], 0, sizeof(maix_ble_dev_t));
        } else {
            /* Replace weakest non-LEA device if new one has better RSSI or is LE Audio */
            int worst = -1;
            for (int i = 0; i < s_dev_count; i++) {
                if (s_devs[i].is_le_audio && !is_lea) continue;
                if (worst < 0 || s_devs[i].rssi < s_devs[worst].rssi) worst = i;
            }
            if (worst < 0 || (!is_lea && rssi <= s_devs[worst].rssi)) {
                xSemaphoreGive(s_lock);
                return;
            }
            idx = worst;
            memset(&s_devs[idx], 0, sizeof(maix_ble_dev_t));
        }
        memcpy(s_devs[idx].addr, addr->val, 6);
        s_devs[idx].addr_type = addr->type;
        format_addr(addr->val, s_devs[idx].addr_str);
        snprintf(s_devs[idx].name, sizeof(s_devs[idx].name), "BLE-%02X%02X", addr->val[1], addr->val[0]);
    }

    s_devs[idx].rssi = rssi;
    s_devs[idx].last_seen_ms = now_ms();
    if (connectable) s_devs[idx].connectable = true;
    if (appearance) s_devs[idx].appearance = appearance;
    if (is_lea) s_devs[idx].is_le_audio = true;
    if (is_hid) s_devs[idx].is_hid = true;
    if (parsed_name[0]) {
        strlcpy(s_devs[idx].name, parsed_name, sizeof(s_devs[idx].name));
    }

    s_st.scan_count = s_dev_count;
    xSemaphoreGive(s_lock);
}

/* --- GATT Reads & Discovery Callbacks --- */

static int on_gatt_read_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                           struct ble_gatt_attr *attr, void *arg)
{
    int which = (int)(intptr_t)arg;
    if (error->status != 0 || !attr || !attr->om) {
        return 0;
    }

    uint8_t buf[40] = {0};
    uint16_t len = OS_MBUF_PKTLEN(attr->om);
    if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
    ble_hs_mbuf_to_flat(attr->om, buf, len, NULL);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (conn_handle == s_conn_handle) {
        if (which == 1 && len > 0) {
            /* GAP Device Name */
            for (uint16_t i = 0; i < len; i++) {
                if (buf[i] < 32 || buf[i] >= 127) buf[i] = ' ';
            }
            buf[len] = '\0';
            strlcpy(s_st.peer_name, (const char *)buf, sizeof(s_st.peer_name));
            snprintf(s_st.status, sizeof(s_st.status), "Connected: %.24s", s_st.peer_name);
        } else if (which == 2 && len >= 1) {
            /* Battery Level (0..100%) */
            s_st.battery_pct = (int)buf[0];
        } else if (which == 3 && len >= 3) {
            /* VCS Volume State: [0]=volume(0..255), [1]=mute(0/1), [2]=change_counter */
            s_st.vcs_volume = (int)buf[0];
            s_st.vcs_mute = (buf[1] != 0);
            s_gatt.vcs_change_cnt = buf[2];
        }
    }
    xSemaphoreGive(s_lock);
    return 0;
}

static int on_chr_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                          const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    if (error->status == 0 && chr) {
        if (chr->uuid.u.type == BLE_UUID_TYPE_16) {
            uint16_t u = chr->uuid.u16.value;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (u == UUID_CHR_DEV_NAME)  s_gatt.chr_dev_name = chr->val_handle;
            if (u == UUID_CHR_BAT_LEVEL) s_gatt.chr_bat_level = chr->val_handle;
            if (u == UUID_CHR_VCS_STATE) s_gatt.chr_vcs_state = chr->val_handle;
            if (u == UUID_CHR_VCS_CP)    s_gatt.chr_vcs_cp = chr->val_handle;
            xSemaphoreGive(s_lock);
        }
        return 0;
    }

    if (error->status == BLE_HS_EDONE || error->status != 0) {
        start_next_chr_disc(conn_handle);
    }
    return 0;
}

static void start_next_chr_disc(uint16_t conn_handle)
{
    uint16_t start_h = 0, end_h = 0;
    uint16_t rd_name = 0, rd_bat = 0, rd_vcs = 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    while (s_gatt.disc_stage < 3) {
        uint8_t stg = s_gatt.disc_stage++;
        if (stg == 0 && s_gatt.svc_gap_start && s_gatt.svc_gap_end >= s_gatt.svc_gap_start) {
            start_h = s_gatt.svc_gap_start;
            end_h = s_gatt.svc_gap_end;
            break;
        }
        if (stg == 1 && s_gatt.svc_bas_start && s_gatt.svc_bas_end >= s_gatt.svc_bas_start) {
            start_h = s_gatt.svc_bas_start;
            end_h = s_gatt.svc_bas_end;
            break;
        }
        if (stg == 2 && s_gatt.svc_vcs_start && s_gatt.svc_vcs_end >= s_gatt.svc_vcs_start) {
            start_h = s_gatt.svc_vcs_start;
            end_h = s_gatt.svc_vcs_end;
            break;
        }
    }
    if (start_h == 0) {
        rd_name = s_gatt.chr_dev_name;
        rd_bat = s_gatt.chr_bat_level;
        rd_vcs = s_gatt.chr_vcs_state;
    }
    xSemaphoreGive(s_lock);

    if (start_h != 0) {
        ble_gattc_disc_all_chrs(conn_handle, start_h, end_h, on_chr_disc_cb, NULL);
        return;
    }

    /* Trigger initial GATT reads once characteristic discovery finishes */
    if (rd_name) ble_gattc_read(conn_handle, rd_name, on_gatt_read_cb, (void *)(intptr_t)1);
    if (rd_bat)  ble_gattc_read(conn_handle, rd_bat,  on_gatt_read_cb, (void *)(intptr_t)2);
    if (rd_vcs)  ble_gattc_read(conn_handle, rd_vcs,  on_gatt_read_cb, (void *)(intptr_t)3);
}

static int on_svc_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                          const struct ble_gatt_svc *svc, void *arg)
{
    (void)arg;
    if (error->status == 0 && svc) {
        char ustr[40] = {0};
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (svc->uuid.u.type == BLE_UUID_TYPE_16) {
            uint16_t u = svc->uuid.u16.value;
            const char *lbl = known_uuid16_label(u);
            if (lbl) snprintf(ustr, sizeof(ustr), "0x%04X %s", u, lbl);
            else     snprintf(ustr, sizeof(ustr), "0x%04X", u);

            if (u == UUID_SVC_GAP) {
                s_gatt.svc_gap_start = svc->start_handle;
                s_gatt.svc_gap_end = svc->end_handle;
            } else if (u == UUID_SVC_BAS) {
                s_gatt.svc_bas_start = svc->start_handle;
                s_gatt.svc_bas_end = svc->end_handle;
            } else if (u == UUID_SVC_VCS) {
                s_st.has_vcs = true;
                s_gatt.svc_vcs_start = svc->start_handle;
                s_gatt.svc_vcs_end = svc->end_handle;
            } else if (u == UUID_SVC_PACS) {
                s_st.has_pacs = true;
            } else if (u == UUID_SVC_ASCS) {
                s_st.has_ascs = true;
            } else if (u == UUID_SVC_MCS || u == UUID_SVC_GMCS) {
                s_st.has_mcs = true;
            } else if (u == UUID_SVC_HID) {
                s_st.has_hid = true;
            }
        } else {
            ble_uuid_to_str(&svc->uuid.u, ustr);
        }
        if (s_st.service_count < MAIX_BLE_MAX_SERVICES && ustr[0]) {
            strlcpy(s_st.services[s_st.service_count++], ustr, sizeof(s_st.services[0]));
        }
        xSemaphoreGive(s_lock);
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "GATT discovery complete (%d services, PACS=%d ASCS=%d VCS=%d)",
                 s_st.service_count, s_st.has_pacs, s_st.has_ascs, s_st.has_vcs);
        start_next_chr_disc(conn_handle);
    }
    return 0;
}

static int on_vcs_write_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                           struct ble_gatt_attr *attr, void *arg)
{
    (void)attr;
    (void)arg;
    if (error->status == 0) {
        uint16_t st_h = 0;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        st_h = s_gatt.chr_vcs_state;
        xSemaphoreGive(s_lock);
        if (st_h) {
            ble_gattc_read(conn_handle, st_h, on_gatt_read_cb, (void *)(intptr_t)3);
        }
    } else {
        ESP_LOGW(TAG, "VCS write status=%d", error->status);
    }
    return 0;
}

/* --- GAP Event Handler --- */

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    struct ble_gap_conn_desc desc;

    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        bool connectable = (event->disc.event_type == BLE_HCI_ADV_RPT_EVTYPE_ADV_IND ||
                            event->disc.event_type == BLE_HCI_ADV_RPT_EVTYPE_DIR_IND);
        upsert_scanned_dev(&event->disc.addr, event->disc.rssi, connectable,
                           event->disc.data, event->disc.length_data);
        return 0;
    }

    case BLE_GAP_EVENT_DISC_COMPLETE:
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.scanning = false;
        if (!s_st.connected && !s_st.connecting) {
            snprintf(s_st.status, sizeof(s_st.status), "Found %d BLE device%s",
                     s_dev_count, s_dev_count == 1 ? "" : "s");
        }
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "BLE scan complete: %d devices", s_dev_count);
        return 0;

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            uint16_t ch = event->connect.conn_handle;
            int rc = ble_gap_conn_find(ch, &desc);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_conn_handle = ch;
            s_st.connecting = false;
            s_st.connected = true;
            s_st.scanning = false;
            s_st.battery_pct = -1;
            s_st.vcs_volume = -1;
            s_st.vcs_mute = false;
            s_st.has_pacs = s_st.has_ascs = s_st.has_vcs = s_st.has_mcs = s_st.has_hid = false;
            s_st.service_count = 0;
            memset(&s_gatt, 0, sizeof(s_gatt));
            if (rc == 0) {
                format_addr(desc.peer_id_addr.val, s_st.peer_addr);
                s_st.peer_addr_type = desc.peer_id_addr.type;
                s_st.encrypted = desc.sec_state.encrypted;
                s_st.bonded = desc.sec_state.bonded;
            }
            snprintf(s_st.status, sizeof(s_st.status), "Connected: %.24s",
                     s_st.peer_name[0] ? s_st.peer_name : s_st.peer_addr);
            xSemaphoreGive(s_lock);

            save_last_peer_nvs(s_st.peer_addr, s_st.peer_addr_type, s_st.peer_name);
            ESP_LOGI(TAG, "BLE connected handle=%u peer=%s", ch, s_st.peer_addr);

            ble_gattc_exchange_mtu(ch, NULL, NULL);
            ble_gap_security_initiate(ch);
            ble_gattc_disc_all_svcs(ch, on_svc_disc_cb, NULL);
        } else {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.connecting = false;
            s_st.connected = false;
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            snprintf(s_st.status, sizeof(s_st.status), "Connect failed (err %d)", event->connect.status);
            xSemaphoreGive(s_lock);
            ESP_LOGW(TAG, "BLE connect failed status=%d", event->connect.status);
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_st.connected = false;
        s_st.connecting = false;
        s_st.encrypted = false;
        s_st.bonded = false;
        s_st.battery_pct = -1;
        s_st.vcs_volume = -1;
        s_st.has_pacs = s_st.has_ascs = s_st.has_vcs = s_st.has_mcs = s_st.has_hid = false;
        s_st.service_count = 0;
        memset(&s_gatt, 0, sizeof(s_gatt));
        snprintf(s_st.status, sizeof(s_st.status), "Disconnected (0x%02X)", event->disconnect.reason & 0xFF);
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "BLE disconnected reason=0x%x", event->disconnect.reason);
        return 0;

    case BLE_GAP_EVENT_ENC_CHANGE:
        if (ble_gap_conn_find(event->enc_change.conn_handle, &desc) == 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.encrypted = desc.sec_state.encrypted;
            s_st.bonded = desc.sec_state.bonded;
            xSemaphoreGive(s_lock);
            ESP_LOGI(TAG, "BLE security status=%d enc=%d bond=%d",
                     event->enc_change.status, desc.sec_state.encrypted, desc.sec_state.bonded);
            if (event->enc_change.status == 0 && s_st.service_count == 0) {
                ble_gattc_disc_all_svcs(event->enc_change.conn_handle, on_svc_disc_cb, NULL);
            }
        }
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint16_t ah = event->notify_rx.attr_handle;
        uint8_t buf[16] = {0};
        uint16_t len = event->notify_rx.om ? OS_MBUF_PKTLEN(event->notify_rx.om) : 0;
        if (len > sizeof(buf)) len = sizeof(buf);
        if (len > 0) ble_hs_mbuf_to_flat(event->notify_rx.om, buf, len, NULL);

        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (ah == s_gatt.chr_bat_level && len >= 1) {
            s_st.battery_pct = (int)buf[0];
        } else if (ah == s_gatt.chr_vcs_state && len >= 3) {
            s_st.vcs_volume = (int)buf[0];
            s_st.vcs_mute = (buf[1] != 0);
            s_gatt.vcs_change_cnt = buf[2];
        }
        xSemaphoreGive(s_lock);
        return 0;
    }

    default:
        return 0;
    }
}

/* --- NimBLE Host Sync & Task --- */

static void ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE host reset reason=%d", reason);
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.synced = false;
        s_st.scanning = false;
        s_st.connected = false;
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        snprintf(s_st.status, sizeof(s_st.status), "BLE reset (%d)", reason);
        xSemaphoreGive(s_lock);
    }
}

static void ble_on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_util_ensure_addr failed rc=%d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto failed rc=%d", rc);
        return;
    }

    uint8_t addr_val[6] = {0};
    ble_hs_id_copy_addr(s_own_addr_type, addr_val, NULL);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.synced = true;
    format_addr(addr_val, s_st.own_addr);
    snprintf(s_st.status, sizeof(s_st.status), "BLE Ready (%s)", s_st.own_addr);
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "ESP32-C6 BLE 5.3 ready via esp_hosted VHCI, MAC=%s", s_st.own_addr);
}

static void ble_host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "NimBLE host task running");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void ble_init_task(void *arg)
{
    (void)arg;
    /* Ensure esp_hosted SDIO transport to ESP32-C6 is up */
    esp_hosted_connect_to_slave();

    esp_err_t err = esp_hosted_bt_controller_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_hosted_bt_controller_init: %s (continuing)", esp_err_to_name(err));
    }
    err = esp_hosted_bt_controller_enable();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_hosted_bt_controller_enable: %s (continuing)", esp_err_to_name(err));
    }

    err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snprintf(s_st.status, sizeof(s_st.status), "BLE init err (%s)", esp_err_to_name(err));
        xSemaphoreGive(s_lock);
        vTaskDelete(NULL);
        return;
    }

    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    /* Just Works + LE Secure Connections + Bonding for earphones & BLE peripherals */
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set("MaixP4-EYE");
    ble_store_config_init();

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.initialized = true;
    strlcpy(s_st.status, "Syncing C6 BLE...", sizeof(s_st.status));
    xSemaphoreGive(s_lock);

    nimble_port_freertos_init(ble_host_task);
    vTaskDelete(NULL);
}

/* --- Public API --- */

void maix_ble_start_async(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_started) {
        xSemaphoreGive(s_lock);
        return;
    }
    s_started = true;
    xSemaphoreGive(s_lock);

    xTaskCreatePinnedToCore(ble_init_task, "maix_ble_init", 6144, NULL, 4, NULL, 1);
}

void maix_ble_get_status(maix_ble_status_t *out)
{
    if (!out) return;
    if (!s_lock) {
        *out = s_st;
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_st.connected && s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        int8_t rssi = 0;
        if (ble_gap_conn_rssi(s_conn_handle, &rssi) == 0) {
            s_st.peer_rssi = rssi;
        }
    }
    *out = s_st;
    xSemaphoreGive(s_lock);
}

int maix_ble_get_devices(maix_ble_dev_t *out_devs, int max_devs)
{
    if (!out_devs || max_devs <= 0 || !s_lock) return 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_dev_count < max_devs ? s_dev_count : max_devs;
    if (n > 0) {
        memcpy(out_devs, s_devs, (size_t)n * sizeof(maix_ble_dev_t));
    }
    xSemaphoreGive(s_lock);
    if (n > 1) {
        qsort(out_devs, (size_t)n, sizeof(maix_ble_dev_t), dev_sort_cmp);
    }
    return n;
}

esp_err_t maix_ble_scan_start(uint32_t duration_ms)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_st.synced) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    if (s_st.scanning) {
        xSemaphoreGive(s_lock);
        return ESP_OK;
    }
    s_dev_count = 0;
    s_st.scan_count = 0;
    s_st.scanning = true;
    strlcpy(s_st.status, "Scanning BLE...", sizeof(s_st.status));
    xSemaphoreGive(s_lock);

    struct ble_gap_disc_params dp;
    memset(&dp, 0, sizeof(dp));
    dp.filter_duplicates = 0; /* Keep updating name from scan responses + live RSSI */
    dp.passive = 0;           /* Active scan to retrieve Complete Local Name */
    dp.itvl = 0x0050;         /* 50ms */
    dp.window = 0x0030;       /* 30ms */

    int32_t dur = (duration_ms > 0) ? (int32_t)duration_ms : 8000;
    int rc = ble_gap_disc(s_own_addr_type, dur, &dp, ble_gap_event_cb, NULL);
    if (rc != 0) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.scanning = false;
        snprintf(s_st.status, sizeof(s_st.status), "Scan err (%d)", rc);
        xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "ble_gap_disc failed rc=%d", rc);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "BLE scan started (%ld ms)", (long)dur);
    return ESP_OK;
}

esp_err_t maix_ble_scan_stop(void)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    int rc = ble_gap_disc_cancel();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.scanning = false;
    xSemaphoreGive(s_lock);
    return (rc == 0 || rc == BLE_HS_EALREADY) ? ESP_OK : ESP_FAIL;
}

esp_err_t maix_ble_connect(const char *addr_str, uint8_t addr_type)
{
    if (!s_lock || !addr_str) return ESP_ERR_INVALID_ARG;
    ble_addr_t target;
    memset(&target, 0, sizeof(target));
    if (!parse_addr(addr_str, target.val)) return ESP_ERR_INVALID_ARG;
    target.type = addr_type;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_st.synced) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    bool was_scanning = s_st.scanning;
    uint16_t prev_conn = s_conn_handle;
    char known_name[36] = {0};
    for (int i = 0; i < s_dev_count; i++) {
        if (memcmp(s_devs[i].addr, target.val, 6) == 0) {
            strlcpy(known_name, s_devs[i].name, sizeof(known_name));
            target.type = s_devs[i].addr_type;
            break;
        }
    }
    strlcpy(s_st.peer_name, known_name[0] ? known_name : addr_str, sizeof(s_st.peer_name));
    strlcpy(s_st.peer_addr, addr_str, sizeof(s_st.peer_addr));
    s_st.peer_addr_type = target.type;
    s_st.connecting = true;
    snprintf(s_st.status, sizeof(s_st.status), "Connecting %.20s...", s_st.peer_name);
    xSemaphoreGive(s_lock);

    if (was_scanning) {
        ble_gap_disc_cancel();
    }
    if (prev_conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(prev_conn, BLE_ERR_REM_USER_CONN_TERM);
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    int rc = ble_gap_connect(s_own_addr_type, &target, 10000, NULL, ble_gap_event_cb, NULL);
    if (rc != 0) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.connecting = false;
        snprintf(s_st.status, sizeof(s_st.status), "Connect err (%d)", rc);
        xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "ble_gap_connect(%s) failed rc=%d", addr_str, rc);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t maix_ble_connect_index(int index)
{
    maix_ble_dev_t devs[MAIX_BLE_MAX_DEVS];
    int n = maix_ble_get_devices(devs, MAIX_BLE_MAX_DEVS);
    if (index < 0 || index >= n) return ESP_ERR_INVALID_ARG;
    return maix_ble_connect(devs[index].addr_str, devs[index].addr_type);
}

esp_err_t maix_ble_disconnect(void)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint16_t ch = s_conn_handle;
    xSemaphoreGive(s_lock);

    if (ch == BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_conn_cancel();
        return ESP_OK;
    }
    int rc = ble_gap_terminate(ch, BLE_ERR_REM_USER_CONN_TERM);
    return rc == 0 ? ESP_OK : ESP_FAIL;
}

esp_err_t maix_ble_set_volume(uint8_t vol_0_255)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint16_t ch = s_conn_handle;
    uint16_t cp_h = s_gatt.chr_vcs_cp;
    uint8_t cnt = s_gatt.vcs_change_cnt;
    xSemaphoreGive(s_lock);

    if (ch == BLE_HS_CONN_HANDLE_NONE || cp_h == 0) return ESP_ERR_NOT_SUPPORTED;
    uint8_t cmd[3] = {VCS_OP_SET_ABS_VOL, cnt, vol_0_255};
    int rc = ble_gattc_write_flat(ch, cp_h, cmd, sizeof(cmd), on_vcs_write_cb, NULL);
    return rc == 0 ? ESP_OK : ESP_FAIL;
}

esp_err_t maix_ble_volume_step(int delta)
{
    if (!s_lock || delta == 0) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint16_t ch = s_conn_handle;
    uint16_t cp_h = s_gatt.chr_vcs_cp;
    uint8_t cnt = s_gatt.vcs_change_cnt;
    xSemaphoreGive(s_lock);

    if (ch == BLE_HS_CONN_HANDLE_NONE || cp_h == 0) return ESP_ERR_NOT_SUPPORTED;
    uint8_t cmd[2] = {(uint8_t)(delta > 0 ? VCS_OP_REL_VOL_UP : VCS_OP_REL_VOL_DOWN), cnt};
    int rc = ble_gattc_write_flat(ch, cp_h, cmd, sizeof(cmd), on_vcs_write_cb, NULL);
    return rc == 0 ? ESP_OK : ESP_FAIL;
}

esp_err_t maix_ble_toggle_mute(void)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint16_t ch = s_conn_handle;
    uint16_t cp_h = s_gatt.chr_vcs_cp;
    uint8_t cnt = s_gatt.vcs_change_cnt;
    bool cur_mute = s_st.vcs_mute;
    xSemaphoreGive(s_lock);

    if (ch == BLE_HS_CONN_HANDLE_NONE || cp_h == 0) return ESP_ERR_NOT_SUPPORTED;
    uint8_t cmd[2] = {(uint8_t)(cur_mute ? VCS_OP_UNMUTE : VCS_OP_MUTE), cnt};
    int rc = ble_gattc_write_flat(ch, cp_h, cmd, sizeof(cmd), on_vcs_write_cb, NULL);
    return rc == 0 ? ESP_OK : ESP_FAIL;
}

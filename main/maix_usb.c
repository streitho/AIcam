#include "maix_usb.h"
#include "maix_hw.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "bsp/esp32_p4_eye.h"
#include "driver/sdmmc_host.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "sdmmc_cmd.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_msc.h"
#include "tinyusb_net.h"
#include "wear_levelling.h"
#include "hal/usb_dwc_hal.h"
#include "hal/usb_dwc_ll.h"
#include "soc/usb_utmi_struct.h"

#ifndef CONFIG_WL_SECTOR_SIZE
#define CONFIG_WL_SECTOR_SIZE 4096
#endif

static const char *TAG = "maix_usb";

static SemaphoreHandle_t s_lock = NULL;
static maix_usb_status_t s_st = {
    .lan_enabled = true,
    .lan_ip = MAIX_USB_LAN_IP,
    .status = "USB LAN Ready (192.168.7.1)",
};

static esp_netif_t *s_usb_netif = NULL;
static uint8_t s_usb_mac[6] = {0};
static uint8_t s_rhport =
#ifdef TINYUSB_PORT_DEFAULT_HS
    (uint8_t)TINYUSB_PORT_DEFAULT_HS;
#else
    0;
#endif

static wl_handle_t s_wl_handle = WL_INVALID_HANDLE;
static sd_pwr_ctrl_handle_t s_sd_ldo = NULL;
static sdmmc_card_t *s_sd_card = NULL;
static tinyusb_msc_storage_handle_t s_msc_p4 = NULL;
static tinyusb_msc_storage_handle_t s_msc_sd = NULL;
static bool s_tusb_installed = false;

/* Keep ESP32-P4 HS OTG root port at Full-Speed (12 Mbps) ONLY while in USB Host mode
 * so Full-Speed devices (like XIAO ESP32-C6 MR60FDA2 303a:1001) work both directly AND
 * behind USB 2.0 hubs (IDF 5.5 has no HS->FS Transaction Translator). TinyUSB Device
 * mode never calls hcd_port_command, so Device LAN/MSC stays 480 Mbps High-Speed. */
static void usb_host_force_fs_utmi(void)
{
    usb_dwc_dev_t *hw = &USB_DWC_HS;
    usb_dwc_ll_hcfg_set_fsls_supp_only(hw);
    hw->hcfg_reg.fslspclksel = 0;
    usb_dwc_hfir_reg_t hfir = { .val = hw->hfir_reg.val };
    hfir.hfirrldctrl = 0;
    hfir.frint = 29999;
    hw->hfir_reg.val = hfir.val;
    USB_UTMI.fc_06.det_fseop_en = 1;
    USB_UTMI.fc_06.pre_hphy_lsie = 1;
}

esp_err_t __real_hcd_port_command(void *port, int command);
esp_err_t __wrap_hcd_port_command(void *port, int command)
{
    if (s_st.usb_host_mode && command == 0) usb_host_force_fs_utmi(); /* POWER_ON */
    esp_err_t e = __real_hcd_port_command(port, command);
    if (s_st.usb_host_mode && command == 2) usb_host_force_fs_utmi(); /* RESET */
    return e;
}

static void mkdir_p_usb(const char *path)
{
    struct stat st;
    if (stat(path, &st) != 0) {
        mkdir(path, 0775);
    }
}

static void update_status_str_locked(void)
{
    if (s_st.usb_host_mode) {
        snprintf(s_st.status, sizeof(s_st.status), "USB Host Mode (60GHz Radar)");
    } else if (s_st.drive_exposed && s_st.lan_enabled) {
        snprintf(s_st.status, sizeof(s_st.status), "USB LAN (%s) + Drive", s_st.lan_ip);
    } else if (s_st.drive_exposed) {
        snprintf(s_st.status, sizeof(s_st.status), "USB External Drive (%s%s)",
                 s_st.p4_drive_ready ? "P4" : "",
                 (s_st.p4_drive_ready && s_st.sd_drive_ready) ? "+SD" : (s_st.sd_drive_ready ? "SD" : ""));
    } else if (s_st.lan_enabled) {
        snprintf(s_st.status, sizeof(s_st.status),
                 s_st.usb_attached ? "USB LAN ON: %s" : "USB LAN Ready (%s)",
                 s_st.lan_ip);
    } else {
        snprintf(s_st.status, sizeof(s_st.status), "USB Data Idle");
    }
}

/* ==================== USB CDC-NCM <-> esp_netif Glue ==================== */

static esp_err_t usb_netif_transmit(void *h, void *buffer, size_t len)
{
    (void)h;
    if (!buffer || len == 0 || len > 1600) return ESP_OK;
    if (!s_st.lan_enabled || !s_st.usb_attached) return ESP_OK;

    void *copy = malloc(len);
    if (!copy) return ESP_ERR_NO_MEM;
    memcpy(copy, buffer, len);

    if (tinyusb_net_send_async(copy, (uint16_t)len, copy) != ESP_OK) {
        free(copy);
    }
    return ESP_OK;
}

static void usb_netif_free_rx(void *h, void *buffer)
{
    (void)h;
    free(buffer);
}

static esp_err_t tusb_net_rx_cb(void *buffer, uint16_t len, void *ctx)
{
    (void)ctx;
    if (!s_usb_netif || !s_st.lan_enabled || !buffer || len == 0) return ESP_OK;

    void *copy = malloc(len);
    if (!copy) return ESP_ERR_NO_MEM;
    memcpy(copy, buffer, len);

    if (esp_netif_receive(s_usb_netif, copy, len, NULL) != ESP_OK) {
        free(copy);
    }
    return ESP_OK;
}

static void tusb_net_free_tx_cb(void *buffer, void *ctx)
{
    (void)ctx;
    free(buffer);
}

static void tusb_net_init_cb(void *ctx)
{
    (void)ctx;
    bool en = s_st.lan_enabled;
    tud_network_link_state(s_rhport, en);
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.lan_up = en && s_st.usb_attached;
        update_status_str_locked();
        xSemaphoreGive(s_lock);
    }
}

static void tusb_device_event_cb(tinyusb_event_t *event, void *arg)
{
    (void)arg;
    if (!event) return;
    s_rhport = event->rhport;
    if (event->id == TINYUSB_EVENT_ATTACHED) {
        bool en = s_st.lan_enabled;
        tud_network_link_state(s_rhport, en);
        if (s_lock) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.usb_attached = true;
            s_st.lan_up = en;
            update_status_str_locked();
            xSemaphoreGive(s_lock);
        }
        ESP_LOGI(TAG, "USB 2.0 HS Data port attached (LAN=%s, Drive=%s)",
                 en ? "ON" : "OFF", s_st.drive_exposed ? "USB" : "P4");
    } else if (event->id == TINYUSB_EVENT_DETACHED) {
        if (s_lock) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.usb_attached = false;
            s_st.lan_up = false;
            update_status_str_locked();
            xSemaphoreGive(s_lock);
        }
        ESP_LOGI(TAG, "USB 2.0 HS Data port detached");
    }
}

static void msc_storage_event_cb(tinyusb_msc_storage_handle_t handle, tinyusb_msc_event_t *event, void *arg)
{
    (void)arg;
    if (!event) return;
    if (event->id == TINYUSB_MSC_EVENT_MOUNT_COMPLETE) {
        bool is_app = (event->mount_point == TINYUSB_MSC_STORAGE_MOUNT_APP);
        if (s_lock) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (handle == s_msc_p4) s_st.p4_local_mounted = is_app;
            if (handle == s_msc_sd) s_st.sd_local_mounted = is_app;
            update_status_str_locked();
            xSemaphoreGive(s_lock);
        }
        ESP_LOGI(TAG, "MSC %s -> %s",
                 handle == s_msc_sd ? "microSD" : "P4-Flash",
                 is_app ? "P4 Local" : "USB Host");
    } else if (event->id == TINYUSB_MSC_EVENT_MOUNT_FAILED) {
        ESP_LOGW(TAG, "MSC mount failed (%s)", handle == s_msc_sd ? "microSD" : "P4-Flash");
    }
}

static esp_err_t init_usb_netif(void)
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

    /* Derive a unique locally-administered MAC from ESP32-P4 base MAC */
    uint8_t base_mac[6] = {0x02, 0x1A, 0x3F, 0x50, 0x04, 0x01};
    esp_read_mac(base_mac, ESP_MAC_EFUSE_FACTORY);
    memcpy(s_usb_mac, base_mac, 6);
    s_usb_mac[0] = (uint8_t)((s_usb_mac[0] | 0x02) & 0xFE); /* unicast + locally administered */
    s_usb_mac[5] ^= 0x5A;

    static const esp_netif_ip_info_t s_usb_ip_info = {
        .ip      = { .addr = ESP_IP4TOADDR(192, 168, 7, 1) },
        .gw      = { .addr = ESP_IP4TOADDR(192, 168, 7, 1) },
        .netmask = { .addr = ESP_IP4TOADDR(255, 255, 255, 0) },
    };

    esp_netif_inherent_config_t base_cfg = {
        .flags = (esp_netif_flags_t)(ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_AUTOUP),
        .ip_info = &s_usb_ip_info,
        .get_ip_event = 0,
        .lost_ip_event = 0,
        .if_key = "USB_NCM_LAN",
        .if_desc = "usb_lan",
        .route_prio = 50,
    };

    esp_netif_driver_ifconfig_t drv_cfg = {
        .handle = (void *)1,
        .transmit = usb_netif_transmit,
        .driver_free_rx_buffer = usb_netif_free_rx,
    };

    esp_netif_config_t cfg = {
        .base = &base_cfg,
        .driver = &drv_cfg,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH,
    };

    s_usb_netif = esp_netif_new(&cfg);
    if (!s_usb_netif) return ESP_ERR_NO_MEM;

    esp_netif_set_mac(s_usb_netif, s_usb_mac);
    esp_netif_action_start(s_usb_netif, NULL, 0, NULL);
    esp_netif_action_connected(s_usb_netif, NULL, 0, NULL);

    /* Do not advertise P4 as default internet gateway so host keeps Wi-Fi/5G internet */
    esp_netif_dhcps_stop(s_usb_netif);
    uint8_t router_offer = 0;
    esp_netif_dhcps_option(s_usb_netif, ESP_NETIF_OP_SET,
                           ESP_NETIF_ROUTER_SOLICITATION_ADDRESS,
                           &router_offer, sizeof(router_offer));
    if (s_st.lan_enabled) {
        esp_netif_dhcps_start(s_usb_netif);
    }

    ESP_LOGI(TAG, "USB-LAN netif ready @ %s (DHCP server for host 192.168.7.2)", MAIX_USB_LAN_IP);
    return ESP_OK;
}

static esp_err_t init_sdcard_raw(void)
{
    bsp_feature_enable(BSP_FEATURE_SD, true);

    sdmmc_host_t host = {0};
    sdmmc_slot_config_t slot = {0};
    bsp_sdcard_get_sdmmc_host(SDMMC_HOST_SLOT_0, &host);
    bsp_sdcard_sdmmc_get_slot(SDMMC_HOST_SLOT_0, &slot);

    sd_pwr_ctrl_ldo_config_t ldo_cfg = { .ldo_chan_id = 4 };
    esp_err_t err = sd_pwr_ctrl_new_on_chip_ldo(&ldo_cfg, &s_sd_ldo);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD LDO init failed: %s", esp_err_to_name(err));
        return err;
    }
    host.pwr_ctrl_handle = s_sd_ldo;

    err = sdmmc_host_init();
    if (err != ESP_OK) return err;

    err = sdmmc_host_init_slot(host.slot, &slot);
    if (err != ESP_OK) {
        sdmmc_host_deinit();
        return err;
    }

    s_sd_card = (sdmmc_card_t *)calloc(1, sizeof(sdmmc_card_t));
    if (!s_sd_card) {
        sdmmc_host_deinit();
        return ESP_ERR_NO_MEM;
    }

    err = sdmmc_card_init(&host, s_sd_card);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "No microSD card detected (%s)", esp_err_to_name(err));
        free(s_sd_card);
        s_sd_card = NULL;
        sdmmc_host_deinit();
        return err;
    }
    ESP_LOGI(TAG, "microSD raw card ready: %s (%llu MB)",
             s_sd_card->cid.name,
             ((uint64_t)s_sd_card->csd.capacity * s_sd_card->csd.sector_size) / (1024ULL * 1024ULL));
    return ESP_OK;
}

static void init_msc_luns(void)
{
    tinyusb_msc_driver_config_t drv_cfg = {
        .user_flags = { .auto_mount_off = 1 }, /* Keep drives on P4 until user flips USB Drive ON */
        .callback = msc_storage_event_cb,
        .callback_arg = NULL,
    };
    esp_err_t err = tinyusb_msc_install_driver(&drv_cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "tinyusb_msc_install_driver failed: %s", esp_err_to_name(err));
        return;
    }

    /* LUN 0: P4 internal FAT wear-levelling partition ("p4_drive" -> /p4disk) */
    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, "p4_drive");
    if (part && wl_mount(part, &s_wl_handle) == ESP_OK) {
        tinyusb_msc_storage_config_t p4_cfg = {
            .medium = { .wl_handle = s_wl_handle },
            .fat_fs = {
                .base_path = MAIX_P4_DISK_ROOT,
                .config = {
                    .max_files = 5,
                    .allocation_unit_size = CONFIG_WL_SECTOR_SIZE,
                },
                .do_not_format = false,
                .format_flags = 0,
            },
            .mount_point = TINYUSB_MSC_STORAGE_MOUNT_APP,
        };
        if (tinyusb_msc_new_storage_spiflash(&p4_cfg, &s_msc_p4) == ESP_OK) {
            s_st.p4_drive_ready = true;
            s_st.p4_local_mounted = true;
            mkdir_p_usb(MAIX_P4_DISK_ROOT "/models");
            mkdir_p_usb(MAIX_P4_DISK_ROOT "/scripts");
            ESP_LOGI(TAG, "LUN 0 ready: P4 Internal Drive at %s", MAIX_P4_DISK_ROOT);
        } else {
            ESP_LOGW(TAG, "Failed to register P4 Flash LUN 0");
        }
    } else {
        ESP_LOGW(TAG, "FAT partition 'p4_drive' not found (reflash partition table for P4 internal USB drive)");
    }

    /* LUN 1: microSD card (/sdcard) */
    if (init_sdcard_raw() == ESP_OK && s_sd_card) {
        tinyusb_msc_storage_config_t sd_cfg = {
            .medium = { .card = s_sd_card },
            .fat_fs = {
                .base_path = MAIX_SD_ROOT,
                .config = {
                    .max_files = 8,
                    .allocation_unit_size = 16 * 1024,
                },
                .do_not_format = true,
                .format_flags = 0,
            },
            .mount_point = TINYUSB_MSC_STORAGE_MOUNT_APP,
        };
        if (tinyusb_msc_new_storage_sdmmc(&sd_cfg, &s_msc_sd) == ESP_OK) {
            s_st.sd_drive_ready = true;
            s_st.sd_local_mounted = true;
            mkdir_p_usb(MAIX_SD_ROOT "/scripts");
            mkdir_p_usb(MAIX_SD_ROOT "/models");
            mkdir_p_usb(MAIX_SD_ROOT "/captures");
            mkdir_p_usb(MAIX_SD_ROOT "/recordings");
            ESP_LOGI(TAG, "LUN 1 ready: microSD Drive at %s", MAIX_SD_ROOT);
        } else {
            ESP_LOGW(TAG, "Failed to register microSD LUN 1");
        }
    }
}

static esp_err_t start_tinyusb_device_stack(void)
{
    if (s_tusb_installed) return ESP_OK;

    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG(tusb_device_event_cb);
    esp_err_t err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }
    s_tusb_installed = true;

    tinyusb_net_config_t net_cfg = {
        .on_recv_callback = tusb_net_rx_cb,
        .free_tx_buffer = tusb_net_free_tx_cb,
        .on_init_callback = tusb_net_init_cb,
        .user_context = NULL,
    };
    memcpy(net_cfg.mac_addr, s_usb_mac, 6);
    err = tinyusb_net_init(&net_cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "tinyusb_net_init failed: %s", esp_err_to_name(err));
    } else {
        tud_network_link_state(s_rhport, s_st.lan_enabled);
    }
    return ESP_OK;
}

static void stop_tinyusb_device_stack(void)
{
    if (!s_tusb_installed) return;
    tinyusb_net_deinit();
    esp_err_t err = tinyusb_driver_uninstall();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "tinyusb_driver_uninstall: %s", esp_err_to_name(err));
    }
    s_tusb_installed = false;
}

esp_err_t maix_usb_init(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (s_st.initialized) return ESP_OK;

    /* 1. Prepare MSC LUNs (P4 Internal Flash + microSD) mounted locally to P4 */
    init_msc_luns();

    /* 2. Prepare USB-LAN esp_netif + DHCP server (192.168.7.1) */
    esp_err_t err = init_usb_netif();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init_usb_netif failed: %s", esp_err_to_name(err));
    }

    /* 3. Install TinyUSB Device stack + CDC-NCM on High-Speed USB 2.0 Data port */
    err = start_tinyusb_device_stack();
    if (err != ESP_OK) {
        return err;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.initialized = true;
    update_status_str_locked();
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "USB 2.0 HS Data ready: LAN=%s (%s) | LUNs: P4=%d SD=%d",
             s_st.lan_enabled ? "ON" : "OFF", MAIX_USB_LAN_IP,
             s_st.p4_drive_ready, s_st.sd_drive_ready);
    return ESP_OK;
}

esp_err_t maix_usb_set_lan_enabled(bool enable)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.lan_enabled = enable;
    s_st.lan_up = enable && s_st.usb_attached;
    update_status_str_locked();
    xSemaphoreGive(s_lock);

    if (s_st.initialized && s_tusb_installed) {
        tud_network_link_state(s_rhport, enable);
    }
    if (s_usb_netif && !s_st.usb_host_mode) {
        if (enable) {
            esp_netif_action_connected(s_usb_netif, NULL, 0, NULL);
            esp_netif_dhcps_start(s_usb_netif);
        } else {
            esp_netif_dhcps_stop(s_usb_netif);
            esp_netif_action_disconnected(s_usb_netif, NULL, 0, NULL);
        }
    }
    ESP_LOGI(TAG, "USB LAN Tethering %s (%s)", enable ? "ON" : "OFF", MAIX_USB_LAN_IP);
    return ESP_OK;
}

bool maix_usb_is_lan_enabled(void) { return s_st.lan_enabled; }
bool maix_usb_is_lan_up(void) { return s_st.lan_enabled && s_st.usb_attached; }

esp_err_t maix_usb_set_drive_mode(bool expose_to_usb)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_msc_p4 && !s_msc_sd) {
        ESP_LOGW(TAG, "No MSC storage LUN available");
        return ESP_ERR_NOT_FOUND;
    }

    tinyusb_msc_mount_point_t target = expose_to_usb
        ? TINYUSB_MSC_STORAGE_MOUNT_USB
        : TINYUSB_MSC_STORAGE_MOUNT_APP;

    if (s_msc_p4) {
        tinyusb_msc_set_storage_mount_point(s_msc_p4, target);
    }
    if (s_msc_sd) {
        tinyusb_msc_set_storage_mount_point(s_msc_sd, target);
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.drive_exposed = expose_to_usb;
    if (s_msc_p4) s_st.p4_local_mounted = !expose_to_usb;
    if (s_msc_sd) s_st.sd_local_mounted = !expose_to_usb;
    update_status_str_locked();
    xSemaphoreGive(s_lock);

    if (!expose_to_usb) {
        if (s_st.sd_local_mounted) {
            mkdir_p_usb(MAIX_SD_ROOT "/scripts");
            mkdir_p_usb(MAIX_SD_ROOT "/models");
            mkdir_p_usb(MAIX_SD_ROOT "/captures");
            mkdir_p_usb(MAIX_SD_ROOT "/recordings");
        }
        if (s_st.p4_local_mounted) {
            mkdir_p_usb(MAIX_P4_DISK_ROOT "/models");
            mkdir_p_usb(MAIX_P4_DISK_ROOT "/scripts");
        }
    }
    ESP_LOGI(TAG, "USB External Drives (P4+SD) -> %s", expose_to_usb ? "USB HOST" : "P4 LOCAL");
    return ESP_OK;
}

bool maix_usb_is_drive_exposed(void) { return s_st.drive_exposed; }
bool maix_usb_is_sd_local(void) { return s_st.sd_drive_ready && s_st.sd_local_mounted; }
bool maix_usb_is_p4_local(void) { return s_st.p4_drive_ready && s_st.p4_local_mounted; }
bool maix_usb_is_host_mode(void) { return s_st.usb_host_mode; }

esp_err_t maix_usb_acquire_host_phy(bool enable_host)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (enable_host == s_st.usb_host_mode) return ESP_OK;

    if (enable_host) {
        /* Return external drives to local P4 mount before detaching TinyUSB Device */
        if (s_st.drive_exposed) {
            maix_usb_set_drive_mode(false);
        }
        if (s_usb_netif) {
            esp_netif_dhcps_stop(s_usb_netif);
            esp_netif_action_disconnected(s_usb_netif, NULL, 0, NULL);
        }
        stop_tinyusb_device_stack();
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.usb_attached = false;
        s_st.lan_up = false;
        s_st.usb_host_mode = true;
        update_status_str_locked();
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "Switched USB 2.0 HS OTG -> USB HOST mode");
        return ESP_OK;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.usb_host_mode = false;
    update_status_str_locked();
    xSemaphoreGive(s_lock);

    esp_err_t err = start_tinyusb_device_stack();
    if (err == ESP_OK && s_usb_netif && s_st.lan_enabled) {
        esp_netif_action_connected(s_usb_netif, NULL, 0, NULL);
        esp_netif_dhcps_start(s_usb_netif);
    }
    ESP_LOGI(TAG, "Restored USB 2.0 HS OTG -> TinyUSB DEVICE mode (LAN+Drive)");
    return err;
}

void maix_usb_get_status(maix_usb_status_t *out)
{
    if (!out) return;
    if (!s_lock) {
        *out = s_st;
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_st;
    xSemaphoreGive(s_lock);
}

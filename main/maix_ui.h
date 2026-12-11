#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MAIX_APP_LAUNCHER = 0,
    MAIX_APP_CAMERA,
    MAIX_APP_FILTERS,
    MAIX_APP_FACE_AI,
    MAIX_APP_PERSON_AI,
    MAIX_APP_TINYML_LIST,
    MAIX_APP_TINYML_LIVE,
    MAIX_APP_BLOBS,
    MAIX_APP_QR,
    MAIX_APP_LINE_EDGE,
    MAIX_APP_VEC3D,
    MAIX_APP_RADAR,
    MAIX_APP_PY_APPS,
    MAIX_APP_PY_LIVE,
    MAIX_APP_AUDIO,
    MAIX_APP_SONIC,
    MAIX_APP_BLE,
    MAIX_APP_NETWORK,
    MAIX_APP_WEB_INFO,
    MAIX_APP_COUNT
} maix_app_id_t;

void maix_ui_init(lv_display_t *disp);
void maix_ui_set_app(maix_app_id_t app);
maix_app_id_t maix_ui_get_app(void);
const char *maix_ui_app_name(maix_app_id_t app);

/* Called by maix_py when a Python script calls disp.show(img) */
void maix_ui_push_py_frame(const uint16_t *rgb565_320x240);

/* Triggered remotely by Web IDE when running a script or TinyML model */
void maix_ui_enter_py_live(void);
void maix_ui_launch_tinyml(const char *model_path);

#ifdef __cplusplus
}
#endif

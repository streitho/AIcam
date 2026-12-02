#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*maix_py_frame_cb_t)(const uint16_t *rgb565_320x240);

esp_err_t maix_py_init(void);
void maix_py_set_frame_cb(maix_py_frame_cb_t cb);

/* Run MaixPy v4 script asynchronously in dedicated PSRAM task */
esp_err_t maix_py_run_code(const char *code, const char *name);
esp_err_t maix_py_run_file(const char *path);

/* Request cooperative exit (sets maix.app.need_exit() = True) and wait */
void maix_py_stop(void);
bool maix_py_is_running(void);
const char *maix_py_running_name(void);

/* Live stdout/stderr console ring buffer for Web IDE */
void maix_py_console_clear(void);
size_t maix_py_console_read(char *out, size_t out_cap);

#ifdef __cplusplus
}
#endif

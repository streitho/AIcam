#pragma once

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Play the 240x240 MJPEG boot movie using ESP32-P4 hardware JPEG decoder.
 * Priority: /sdcard/boot.mjpeg -> /spiffs/boot.mjpeg -> embedded boot_movie.mjpeg.
 * Press Button 1 (GPIO 35) or top wheel press (GPIO 2) to skip early. */
void maix_boot_play(lv_display_t *disp);

#ifdef __cplusplus
}
#endif

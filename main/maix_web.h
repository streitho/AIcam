#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Starts MaixVision Web IDE on HTTP port 80 and MJPEG video streamer on port 81 */
esp_err_t maix_web_start(void);

#ifdef __cplusplus
}
#endif

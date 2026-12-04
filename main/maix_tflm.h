#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "maix_ai.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct maix_tflm_ctx maix_tflm_ctx_t;

bool maix_tflm_supported(void);

maix_tflm_ctx_t *maix_tflm_load(const char *path, char *err_buf, size_t err_cap);
void maix_tflm_unload(maix_tflm_ctx_t *ctx);

int  maix_tflm_input_count(const maix_tflm_ctx_t *ctx);
int  maix_tflm_output_count(const maix_tflm_ctx_t *ctx);
bool maix_tflm_tensor_info(const maix_tflm_ctx_t *ctx, bool is_output, int idx, maix_tensor_info_t *out);

bool maix_tflm_set_input_f32(maix_tflm_ctx_t *ctx, int idx, const float *vals, int count);
bool maix_tflm_set_input_rgb565(maix_tflm_ctx_t *ctx, int idx,
                                const uint16_t *rgb565, int src_w, int src_h,
                                const float mean[3], const float scale[3],
                                bool has_norm, bool bgr);

bool maix_tflm_invoke(maix_tflm_ctx_t *ctx, float *out_ms);
int  maix_tflm_get_output_f32(const maix_tflm_ctx_t *ctx, int idx, float *out, int max_count);

#ifdef __cplusplus
}
#endif

#include "maix_tflm.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#if __has_include("tensorflow/lite/micro/micro_interpreter.h")
#define MAIX_HAS_TFLM 1
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/system_setup.h"
#if __has_include("tensorflow/lite/micro/schema/schema_generated.h")
#include "tensorflow/lite/micro/schema/schema_generated.h"
#elif __has_include("tensorflow/lite/schema/schema_generated.h")
#include "tensorflow/lite/schema/schema_generated.h"
#endif
#else
#define MAIX_HAS_TFLM 0
#endif

static const char *TAG = "maix_tflm";

#if MAIX_HAS_TFLM

struct maix_tflm_ctx {
    uint8_t *model_buf;
    size_t model_size;
    uint8_t *arena;
    size_t arena_size;
    const tflite::Model *model;
    tflite::MicroInterpreter *interp;
};

static tflite::MicroMutableOpResolver<72> &get_op_resolver(void)
{
    static bool s_inited = false;
    static tflite::MicroMutableOpResolver<72> s_resolver;
    if (!s_inited) {
        s_inited = true;
        /* Core vision & MLP ops */
        s_resolver.AddConv2D();
        s_resolver.AddDepthwiseConv2D();
        s_resolver.AddTransposeConv();
        s_resolver.AddMaxPool2D();
        s_resolver.AddAveragePool2D();
        s_resolver.AddFullyConnected();
        /* Activations */
        s_resolver.AddRelu();
        s_resolver.AddRelu6();
        s_resolver.AddLeakyRelu();
        s_resolver.AddPrelu();
        s_resolver.AddLogistic();
        s_resolver.AddTanh();
        s_resolver.AddSoftmax();
        s_resolver.AddLogSoftmax();
        s_resolver.AddHardSwish();
        s_resolver.AddElu();
        /* Elementwise & reductions */
        s_resolver.AddAdd();
        s_resolver.AddSub();
        s_resolver.AddMul();
        s_resolver.AddDiv();
        s_resolver.AddMean();
        s_resolver.AddSum();
        s_resolver.AddMaximum();
        s_resolver.AddMinimum();
        s_resolver.AddAbs();
        s_resolver.AddNeg();
        s_resolver.AddExp();
        s_resolver.AddLog();
        s_resolver.AddSqrt();
        s_resolver.AddRsqrt();
        s_resolver.AddSquare();
        s_resolver.AddSquaredDifference();
        s_resolver.AddFloor();
        s_resolver.AddCeil();
        s_resolver.AddRound();
        /* Shape, layout, quantization & detection */
        s_resolver.AddReshape();
        s_resolver.AddTranspose();
        s_resolver.AddConcatenation();
        s_resolver.AddSplit();
        s_resolver.AddSplitV();
        s_resolver.AddSlice();
        s_resolver.AddStridedSlice();
        s_resolver.AddPad();
        s_resolver.AddPadV2();
        s_resolver.AddPack();
        s_resolver.AddUnpack();
        s_resolver.AddSqueeze();
        s_resolver.AddExpandDims();
        s_resolver.AddShape();
        s_resolver.AddGather();
        s_resolver.AddGatherNd();
        s_resolver.AddResizeBilinear();
        s_resolver.AddResizeNearestNeighbor();
        s_resolver.AddSpaceToDepth();
        s_resolver.AddDepthToSpace();
        s_resolver.AddCast();
        s_resolver.AddQuantize();
        s_resolver.AddDequantize();
        s_resolver.AddL2Normalization();
        s_resolver.AddBatchMatMul();
        s_resolver.AddDetectionPostprocess();
        s_resolver.AddArgMax();
        s_resolver.AddArgMin();
        s_resolver.AddEqual();
        s_resolver.AddGreater();
        s_resolver.AddLess();
        s_resolver.AddSelectV2();
        s_resolver.AddFill();
        s_resolver.AddBroadcastTo();
        s_resolver.AddReduceMax();
        s_resolver.AddReduceMin();
    }
    return s_resolver;
}

static inline int clamp_i(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static maix_tensor_dtype_t map_tfl_type(TfLiteType t)
{
    switch (t) {
    case kTfLiteFloat32: return MAIX_TENSOR_DTYPE_F32;
    case kTfLiteInt8:    return MAIX_TENSOR_DTYPE_I8;
    case kTfLiteUInt8:   return MAIX_TENSOR_DTYPE_U8;
    case kTfLiteInt16:   return MAIX_TENSOR_DTYPE_I16;
    case kTfLiteInt32:   return MAIX_TENSOR_DTYPE_I32;
    default:             return MAIX_TENSOR_DTYPE_UNKNOWN;
    }
}

static int tensor_numel(const TfLiteTensor *t)
{
    if (!t || !t->dims || t->dims->size <= 0) return 0;
    int n = 1;
    for (int i = 0; i < t->dims->size; i++) {
        if (t->dims->data[i] <= 0) return 0;
        n *= t->dims->data[i];
    }
    return n;
}

static void write_quant_val(TfLiteTensor *t, int idx, float real_v)
{
    float sc = (t->params.scale != 0.0f) ? t->params.scale : 1.0f;
    int zp = t->params.zero_point;
    switch (t->type) {
    case kTfLiteFloat32:
        t->data.f[idx] = real_v;
        break;
    case kTfLiteInt8: {
        int q = (int)lrintf(real_v / sc) + zp;
        t->data.int8[idx] = (int8_t)clamp_i(q, -128, 127);
        break;
    }
    case kTfLiteUInt8: {
        int q = (int)lrintf(real_v / sc) + zp;
        t->data.uint8[idx] = (uint8_t)clamp_i(q, 0, 255);
        break;
    }
    case kTfLiteInt16: {
        int q = (int)lrintf(real_v / sc) + zp;
        t->data.i16[idx] = (int16_t)clamp_i(q, -32768, 32767);
        break;
    }
    default:
        break;
    }
}

extern "C" bool maix_tflm_supported(void)
{
    return true;
}

extern "C" maix_tflm_ctx_t *maix_tflm_load(const char *path, char *err_buf, size_t err_cap)
{
    if (!path || !path[0]) {
        if (err_buf && err_cap) snprintf(err_buf, err_cap, "Empty TFLite path");
        return NULL;
    }

    FILE *f = fopen(path, "rb");
    if (!f) {
        if (err_buf && err_cap) snprintf(err_buf, err_cap, "Cannot open %s", path);
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    long fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsz <= 32 || fsz > 12 * 1024 * 1024) {
        fclose(f);
        if (err_buf && err_cap) snprintf(err_buf, err_cap, "Bad .tflite size (%ld B)", fsz);
        return NULL;
    }

    uint8_t *buf = (uint8_t *)heap_caps_aligned_alloc(16, (size_t)fsz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        fclose(f);
        if (err_buf && err_cap) snprintf(err_buf, err_cap, "PSRAM alloc failed (%ld B)", fsz);
        return NULL;
    }
    size_t rd = fread(buf, 1, (size_t)fsz, f);
    fclose(f);
    if (rd != (size_t)fsz) {
        heap_caps_free(buf);
        if (err_buf && err_cap) snprintf(err_buf, err_cap, "Short read on .tflite");
        return NULL;
    }

    const tflite::Model *mdl = tflite::GetModel(buf);
    if (!mdl || mdl->version() != TFLITE_SCHEMA_VERSION) {
        heap_caps_free(buf);
        if (err_buf && err_cap) snprintf(err_buf, err_cap, "Invalid TFLite schema version");
        return NULL;
    }

    tflite::MicroMutableOpResolver<72> &resolver = get_op_resolver();

    /* Escalate PSRAM tensor arena size until AllocateTensors succeeds */
    static const size_t k_arena_sizes[] = {
        512 * 1024,
        1536 * 1024,
        3072 * 1024,
        6144 * 1024,
    };

    uint8_t *arena = NULL;
    size_t arena_sz = 0;
    tflite::MicroInterpreter *interp = NULL;

    for (size_t i = 0; i < sizeof(k_arena_sizes) / sizeof(k_arena_sizes[0]); i++) {
        size_t try_sz = k_arena_sizes[i];
        uint8_t *try_arena = (uint8_t *)heap_caps_aligned_alloc(16, try_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!try_arena) continue;

        tflite::MicroInterpreter *try_interp = new tflite::MicroInterpreter(mdl, resolver, try_arena, try_sz);
        if (try_interp && try_interp->AllocateTensors() == kTfLiteOk) {
            arena = try_arena;
            arena_sz = try_sz;
            interp = try_interp;
            break;
        }
        delete try_interp;
        heap_caps_free(try_arena);
    }

    if (!interp) {
        heap_caps_free(buf);
        if (err_buf && err_cap) snprintf(err_buf, err_cap, "TFLM AllocateTensors failed (unsupported op or >6MB arena)");
        return NULL;
    }

    maix_tflm_ctx_t *ctx = (maix_tflm_ctx_t *)calloc(1, sizeof(maix_tflm_ctx_t));
    if (!ctx) {
        delete interp;
        heap_caps_free(arena);
        heap_caps_free(buf);
        return NULL;
    }
    ctx->model_buf = buf;
    ctx->model_size = (size_t)fsz;
    ctx->arena = arena;
    ctx->arena_size = arena_sz;
    ctx->model = mdl;
    ctx->interp = interp;

    ESP_LOGI(TAG, "Loaded TFLite %s (%u KB, arena=%u KB, used=%u KB, in=%u out=%u)",
             path, (unsigned)(fsz / 1024), (unsigned)(arena_sz / 1024),
             (unsigned)(interp->arena_used_bytes() / 1024),
             (unsigned)interp->inputs_size(), (unsigned)interp->outputs_size());
    return ctx;
}

extern "C" void maix_tflm_unload(maix_tflm_ctx_t *ctx)
{
    if (!ctx) return;
    delete ctx->interp;
    if (ctx->arena) heap_caps_free(ctx->arena);
    if (ctx->model_buf) heap_caps_free(ctx->model_buf);
    free(ctx);
}

extern "C" int maix_tflm_input_count(const maix_tflm_ctx_t *ctx)
{
    return (ctx && ctx->interp) ? (int)ctx->interp->inputs_size() : 0;
}

extern "C" int maix_tflm_output_count(const maix_tflm_ctx_t *ctx)
{
    return (ctx && ctx->interp) ? (int)ctx->interp->outputs_size() : 0;
}

extern "C" bool maix_tflm_tensor_info(const maix_tflm_ctx_t *ctx, bool is_output, int idx, maix_tensor_info_t *out)
{
    if (!ctx || !ctx->interp || !out || idx < 0) return false;
    memset(out, 0, sizeof(*out));
    TfLiteTensor *t = is_output
        ? ((size_t)idx < ctx->interp->outputs_size() ? ctx->interp->output(idx) : NULL)
        : ((size_t)idx < ctx->interp->inputs_size() ? ctx->interp->input(idx) : NULL);
    if (!t || !t->dims) return false;

    out->ndims = t->dims->size > 4 ? 4 : t->dims->size;
    for (int i = 0; i < out->ndims; i++) out->dims[i] = t->dims->data[i];
    out->numel = tensor_numel(t);
    out->dtype = map_tfl_type(t->type);
    out->scale = t->params.scale;
    out->zero_point = t->params.zero_point;
    out->exponent = 0;
    snprintf(out->name, sizeof(out->name), "%s%d", is_output ? "out" : "in", idx);
    return true;
}

extern "C" bool maix_tflm_set_input_f32(maix_tflm_ctx_t *ctx, int idx, const float *vals, int count)
{
    if (!ctx || !ctx->interp || !vals || count <= 0) return false;
    if (idx < 0 || (size_t)idx >= ctx->interp->inputs_size()) return false;
    TfLiteTensor *t = ctx->interp->input(idx);
    if (!t) return false;
    int numel = tensor_numel(t);
    int n = count < numel ? count : numel;
    for (int i = 0; i < n; i++) {
        write_quant_val(t, i, vals[i]);
    }
    for (int i = n; i < numel; i++) {
        write_quant_val(t, i, 0.0f);
    }
    return true;
}

extern "C" bool maix_tflm_set_input_rgb565(maix_tflm_ctx_t *ctx, int idx,
                                           const uint16_t *rgb565, int src_w, int src_h,
                                           const float mean[3], const float scale[3],
                                           bool has_norm, bool bgr)
{
    if (!ctx || !ctx->interp || !rgb565 || src_w <= 0 || src_h <= 0) return false;
    if (idx < 0 || (size_t)idx >= ctx->interp->inputs_size()) return false;
    TfLiteTensor *t = ctx->interp->input(idx);
    if (!t || !t->dims) return false;

    int H = 0, W = 0, C = 0;
    bool nchw = false;
    if (t->dims->size == 4) {
        int d1 = t->dims->data[1], d2 = t->dims->data[2], d3 = t->dims->data[3];
        if ((d3 == 1 || d3 == 3) && d1 > 4 && d2 > 4) {
            H = d1; W = d2; C = d3; nchw = false;
        } else if ((d1 == 1 || d1 == 3) && d2 > 4 && d3 > 4) {
            C = d1; H = d2; W = d3; nchw = true;
        } else {
            return false;
        }
    } else if (t->dims->size == 3) {
        int d0 = t->dims->data[0], d1 = t->dims->data[1], d2 = t->dims->data[2];
        if (d2 == 1 || d2 == 3) { H = d0; W = d1; C = d2; nchw = false; }
        else if (d0 == 1 || d0 == 3) { C = d0; H = d1; W = d2; nchw = true; }
        else return false;
    } else {
        return false;
    }

    float m[3] = {0.0f, 0.0f, 0.0f};
    float s[3] = {1.0f / 255.0f, 1.0f / 255.0f, 1.0f / 255.0f};
    bool direct_u8 = false;
    bool direct_i8 = false;

    if (has_norm && mean && scale) {
        for (int c = 0; c < 3; c++) { m[c] = mean[c]; s[c] = scale[c]; }
    } else if (t->type == kTfLiteUInt8) {
        /* Standard TFLite quantized uint8 image inputs map [0..255] directly */
        direct_u8 = true;
    } else if (t->type == kTfLiteInt8) {
        float sc = t->params.scale;
        int zp = t->params.zero_point;
        if (sc <= 0.0f) {
            direct_i8 = true;
        } else {
            float rmin = (-128 - zp) * sc;
            float rmax = (127 - zp) * sc;
            if (rmax > 10.0f) {
                float off = (rmin < -10.0f) ? 128.0f : 0.0f;
                for (int c = 0; c < 3; c++) { m[c] = off; s[c] = 1.0f; }
            } else if (rmin < -0.1f) {
                for (int c = 0; c < 3; c++) { m[c] = 127.5f; s[c] = 1.0f / 127.5f; }
            } else {
                for (int c = 0; c < 3; c++) { m[c] = 0.0f; s[c] = 1.0f / 255.0f; }
            }
        }
    }

    int plane = H * W;
    for (int y = 0; y < H; y++) {
        int sy = (y * src_h) / H;
        if (sy >= src_h) sy = src_h - 1;
        const uint16_t *row = rgb565 + sy * src_w;
        for (int x = 0; x < W; x++) {
            int sx = (x * src_w) / W;
            if (sx >= src_w) sx = src_w - 1;
            uint16_t p = row[sx];
            int r = (p >> 8) & 0xF8; r |= r >> 5;
            int g = (p >> 3) & 0xFC; g |= g >> 6;
            int b = (p << 3) & 0xF8; b |= b >> 5;

            int pix = y * W + x;
            if (C == 1) {
                int gray = (r * 77 + g * 150 + b * 29) >> 8;
                if (direct_u8) t->data.uint8[pix] = (uint8_t)gray;
                else if (direct_i8) t->data.int8[pix] = (int8_t)(gray - 128);
                else write_quant_val(t, pix, ((float)gray - m[0]) * s[0]);
            } else {
                int ch[3] = { bgr ? b : r, g, bgr ? r : b };
                for (int c = 0; c < 3; c++) {
                    int dst_idx = nchw ? (c * plane + pix) : (pix * 3 + c);
                    if (direct_u8) t->data.uint8[dst_idx] = (uint8_t)ch[c];
                    else if (direct_i8) t->data.int8[dst_idx] = (int8_t)(ch[c] - 128);
                    else write_quant_val(t, dst_idx, ((float)ch[c] - m[c]) * s[c]);
                }
            }
        }
    }
    return true;
}

extern "C" bool maix_tflm_invoke(maix_tflm_ctx_t *ctx, float *out_ms)
{
    if (!ctx || !ctx->interp) return false;
    int64_t t0 = esp_timer_get_time();
    TfLiteStatus st = ctx->interp->Invoke();
    int64_t dt = esp_timer_get_time() - t0;
    if (out_ms) *out_ms = (float)dt / 1000.0f;
    return (st == kTfLiteOk);
}

extern "C" int maix_tflm_get_output_f32(const maix_tflm_ctx_t *ctx, int idx, float *out, int max_count)
{
    if (!ctx || !ctx->interp || !out || max_count <= 0) return -1;
    if (idx < 0 || (size_t)idx >= ctx->interp->outputs_size()) return -1;
    TfLiteTensor *t = ctx->interp->output(idx);
    if (!t) return -1;
    int numel = tensor_numel(t);
    int n = numel < max_count ? numel : max_count;
    float sc = (t->params.scale != 0.0f) ? t->params.scale : 1.0f;
    int zp = t->params.zero_point;

    switch (t->type) {
    case kTfLiteFloat32:
        memcpy(out, t->data.f, (size_t)n * sizeof(float));
        return n;
    case kTfLiteInt8:
        for (int i = 0; i < n; i++) out[i] = ((float)t->data.int8[i] - (float)zp) * sc;
        return n;
    case kTfLiteUInt8:
        for (int i = 0; i < n; i++) out[i] = ((float)t->data.uint8[i] - (float)zp) * sc;
        return n;
    case kTfLiteInt16:
        for (int i = 0; i < n; i++) out[i] = ((float)t->data.i16[i] - (float)zp) * sc;
        return n;
    case kTfLiteInt32:
        for (int i = 0; i < n; i++) out[i] = (float)t->data.i32[i];
        return n;
    default:
        return -1;
    }
}

#else /* !MAIX_HAS_TFLM */

extern "C" bool maix_tflm_supported(void) { return false; }

extern "C" maix_tflm_ctx_t *maix_tflm_load(const char *path, char *err_buf, size_t err_cap)
{
    (void)path;
    if (err_buf && err_cap) snprintf(err_buf, err_cap, "esp-tflite-micro not linked");
    return NULL;
}

extern "C" void maix_tflm_unload(maix_tflm_ctx_t *ctx) { (void)ctx; }
extern "C" int  maix_tflm_input_count(const maix_tflm_ctx_t *ctx) { (void)ctx; return 0; }
extern "C" int  maix_tflm_output_count(const maix_tflm_ctx_t *ctx) { (void)ctx; return 0; }
extern "C" bool maix_tflm_tensor_info(const maix_tflm_ctx_t *ctx, bool is_output, int idx, maix_tensor_info_t *out)
{
    (void)ctx; (void)is_output; (void)idx; (void)out;
    return false;
}
extern "C" bool maix_tflm_set_input_f32(maix_tflm_ctx_t *ctx, int idx, const float *vals, int count)
{
    (void)ctx; (void)idx; (void)vals; (void)count;
    return false;
}
extern "C" bool maix_tflm_set_input_rgb565(maix_tflm_ctx_t *ctx, int idx,
                                           const uint16_t *rgb565, int src_w, int src_h,
                                           const float mean[3], const float scale[3],
                                           bool has_norm, bool bgr)
{
    (void)ctx; (void)idx; (void)rgb565; (void)src_w; (void)src_h;
    (void)mean; (void)scale; (void)has_norm; (void)bgr;
    return false;
}
extern "C" bool maix_tflm_invoke(maix_tflm_ctx_t *ctx, float *out_ms)
{
    (void)ctx; (void)out_ms;
    return false;
}
extern "C" int maix_tflm_get_output_f32(const maix_tflm_ctx_t *ctx, int idx, float *out, int max_count)
{
    (void)ctx; (void)idx; (void)out; (void)max_count;
    return -1;
}

#endif

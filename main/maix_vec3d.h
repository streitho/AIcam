#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_VEC3D_MAX_NODES  1024
#define MAIX_VEC3D_MAX_EDGES  2560
#define MAIX_VEC3D_MAX_TRIS   1024

typedef enum {
    MAIX_VEC3D_MODE_SCAN = 0, /* Live 2nd-derivative extraction, KLT tracking & parallax depth */
    MAIX_VEC3D_MODE_VIEW = 1, /* Interactive 3D wireframe viewer (IMU / Visual Gyro / Wheel) */
} maix_vec3d_mode_t;

typedef struct {
    bool active;
    uint16_t id;
    float u, v;          /* 2D pixel position in 320x240 image space */
    float tu, tv;        /* Baked UV pixel coords in 320x240 Gaussian triangle texture atlas */
    float vx, vy;        /* Latest tracked optical flow velocity (px/frame) */
    float x, y, z;       /* Reconstructed 3D coordinates (normalized around origin) */
    float depth_conf;    /* 0..1 depth confidence from motion parallax */
    uint16_t track_age;  /* Consecutive frames successfully tracked */
    uint8_t r, g, b;     /* Sampled node color */
} maix_vec3d_node_t;

typedef struct {
    uint16_t a;          /* Index into nodes[] */
    uint16_t b;          /* Index into nodes[] */
    uint8_t support;     /* 0..100% 2nd-derivative edge support along straight vector */
} maix_vec3d_edge_t;

typedef struct {
    uint16_t a;
    uint16_t b;
    uint16_t c;
} maix_vec3d_tri_t;

typedef struct {
    maix_vec3d_mode_t mode;
    int node_count;
    int edge_count;
    int tri_count;
    int tracked_count;
    bool has_texture;
    float mean_flow;
    float depth_ready_pct; /* % of nodes with parallax 3D depth */
    bool has_hw_imu;       /* true if external I2C IMU (MPU6050/QMI8658) detected */
    bool visual_gyro;      /* true if camera optical flow rotates 3D view */
    bool wireframe_only;   /* hide live RGB background in SCAN mode */
    float yaw, pitch, roll;
    float view_dist;
    char imu_name[24];
    char last_saved[96];
} maix_vec3d_status_t;

/* Initialize 3D vector SfM workspace in PSRAM + probe optional external I2C IMU */
esp_err_t maix_vec3d_init(void);

/* Reset current tracked nodes, edges, and 3D reconstruction */
void maix_vec3d_reset(void);

/* Process one 320x240 RGB565 camera frame and render either SCAN overlay or 3D VIEW into fb */
void maix_vec3d_process_and_render(uint16_t *fb_320x240);

/* Mode & viewer controls */
void maix_vec3d_set_mode(maix_vec3d_mode_t mode);
maix_vec3d_mode_t maix_vec3d_get_mode(void);
void maix_vec3d_set_target_nodes(int n);
void maix_vec3d_step_target_nodes(int delta);
int maix_vec3d_get_target_nodes(void);
void maix_vec3d_set_wireframe_only(bool on);
bool maix_vec3d_get_wireframe_only(void);
void maix_vec3d_set_visual_gyro(bool on);
bool maix_vec3d_get_visual_gyro(void);
void maix_vec3d_orbit_delta(float dyaw_deg, float dpitch_deg);
void maix_vec3d_reset_view(void);

/* Query status */
void maix_vec3d_get_status(maix_vec3d_status_t *out);

/* Save current 3D vector model as Three.js JSON (.three.json) AND glTF 2.0 (.gltf) */
esp_err_t maix_vec3d_save_files(char *out_path, size_t out_path_cap);

/* Build heap-allocated Three.js-compatible JSON string (caller must free) */
char *maix_vec3d_export_threejs_json(void);

/* Build heap-allocated self-contained textured glTF 2.0 JSON string (caller must free) */
char *maix_vec3d_export_gltf_json(void);

/* Encode the cut-out 8-neighbor Gaussian-filtered triangle texture atlas (320x240) to JPEG */
bool maix_vec3d_export_texture_jpeg(uint8_t *dst, size_t dst_cap, size_t *out_len);

#ifdef __cplusplus
}
#endif

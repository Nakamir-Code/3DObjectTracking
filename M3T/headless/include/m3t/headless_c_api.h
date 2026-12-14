// SPDX-License-Identifier: MIT
#ifndef M3T_HEADLESS_C_API_H_
#define M3T_HEADLESS_C_API_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#if defined(M3T_HEADLESS_BUILDING)
#define M3T_C_API __declspec(dllexport)
#else
#define M3T_C_API __declspec(dllimport)
#endif
#else
#define M3T_C_API __attribute__((visibility("default")))
#endif

#define M3T_C_API_VERSION 1
#define M3T_MAX_SCALES 12

typedef struct m3t_session_t *m3t_handle_t;

typedef enum m3t_status_t {
  M3T_OK = 0,
  M3T_ERR_INVALID_ARG = -1,
  M3T_ERR_LOAD_FAILED = -2,
  M3T_ERR_SETUP_FAILED = -3,
  M3T_ERR_NOT_INITIALIZED = -4,
  M3T_ERR_RUNTIME = -5
} m3t_status_t;

typedef enum m3t_pixel_format_t {
  M3T_PIXEL_BGR24 = 0,   // 3 bytes/px (B, G, R)
  M3T_PIXEL_RGB24 = 1,   // 3 bytes/px (R, G, B)
  M3T_PIXEL_RGBA32 = 2,  // 4 bytes/px (R, G, B, A)
  M3T_PIXEL_BGRA32 = 3,  // 4 bytes/px (B, G, R, A)
  M3T_PIXEL_NV12 = 4     // Contiguous Y plane (h * stride) + interleaved UV ((h/2) * stride)
} m3t_pixel_format_t;

// Undistorted pinhole camera intrinsics (OpenCV camera coordinates: +X right, +Y down, +Z forward).
typedef struct m3t_intrinsics_t {
  float fx;
  float fy;
  float cx;
  float cy;
  int32_t width;
  int32_t height;
} m3t_intrinsics_t;

typedef struct m3t_profile_t {
  int32_t n_corr_iterations;
  int32_t n_update_iterations;
  int32_t n_lines_max;
  int32_t n_global_iterations;
  int32_t scales_count;
  int32_t scales[M3T_MAX_SCALES];
  float standard_deviations[M3T_MAX_SCALES];
  float max_considered_line_length;
  float unconsidered_line_length;
  float tikhonov_rotation;
  float tikhonov_translation;
  float learning_rate_f;
  float learning_rate_b;
  int32_t n_histogram_bins;
} m3t_profile_t;

// Pre-adaptation contour and optimization diagnostics for lock-quality gating.
typedef struct m3t_diagnostics_t {
  int32_t total_lines;
  int32_t valid_lines;
  float coverage;
  float contour_contrast;
  float mean_fg_sep;
  float resid_px;
  float hessian_rot_min_eig;
  float hessian_trans_min_eig;
  float grad_norm;
} m3t_diagnostics_t;

typedef struct m3t_model_info_t {
  float maximum_body_diameter;
  float max_contour_length;
  float sphere_radius;
  int32_t n_divides;
  int32_t n_views;
  int32_t n_points;
  float geometry2body_row_major_16[16];
} m3t_model_info_t;

M3T_C_API int32_t m3t_abi_version(void);
M3T_C_API void m3t_default_profile(m3t_profile_t *out_profile);
M3T_C_API void m3t_wide_profile(m3t_profile_t *out_profile);

// Creates a headless region tracker from a precomputed RegionModel .bin cache.
// Does not require the source .obj mesh or an OpenGL context.
// Individual handles are not concurrently thread-safe; distinct handles are independent.
M3T_C_API m3t_status_t m3t_create(const char *region_model_path,
                                  const m3t_intrinsics_t *intrinsics,
                                  const m3t_profile_t *profile,
                                  m3t_handle_t *out_handle);

M3T_C_API m3t_status_t m3t_get_model_info(m3t_handle_t handle,
                                          m3t_model_info_t *out_info);

M3T_C_API m3t_status_t m3t_set_intrinsics(m3t_handle_t handle,
                                          const m3t_intrinsics_t *intrinsics);

M3T_C_API m3t_status_t m3t_set_profile(m3t_handle_t handle,
                                       const m3t_profile_t *profile);

// Runs single-frame pose refinement (Refiner) from a seed pose using isolated temporary
// color histograms so rejected acquisitions never corrupt live tracking histograms.
// Pose matrix is 4x4 row-major mapping object CAD geometry coordinates (meters) to OpenCV
// camera coordinates (meters): p_cam = R * p_geom + t, where t = (m[3], m[7], m[11]).
M3T_C_API m3t_status_t m3t_acquire(m3t_handle_t handle,
                                   const uint8_t *image_data,
                                   int32_t stride_bytes,
                                   m3t_pixel_format_t format,
                                   float *inout_cam_from_geom_row_major_16,
                                   m3t_diagnostics_t *out_diag);

// Runs one correspondence + optimization tracking tick WITHOUT updating color histograms.
// Requires histograms to have been initialized via m3t_commit_histograms(..., reinitialize=1).
// Inspect out_diag before calling m3t_commit_histograms(..., reinitialize=0).
M3T_C_API m3t_status_t m3t_track_step(m3t_handle_t handle,
                                      const uint8_t *image_data,
                                      int32_t stride_bytes,
                                      m3t_pixel_format_t format,
                                      float *inout_cam_from_geom_row_major_16,
                                      m3t_diagnostics_t *out_diag);

// Commits color histograms from the given image and pose (or last pose if cam_from_geom is NULL).
// If image_data is NULL, reuses the image converted by the previous call (not kept for BGR24).
// Pass reinitialize != 0 after acquisition; pass 0 for incremental tracking adaptation.
M3T_C_API m3t_status_t m3t_commit_histograms(
    m3t_handle_t handle, const uint8_t *image_data, int32_t stride_bytes,
    m3t_pixel_format_t format, const float *cam_from_geom_row_major_16,
    int32_t reinitialize);

M3T_C_API void m3t_destroy(m3t_handle_t handle);

#ifdef __cplusplus
}
#endif

#endif  // M3T_HEADLESS_C_API_H_

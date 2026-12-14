// SPDX-License-Identifier: MIT
#include <m3t/body.h>
#include <m3t/camera.h>
#include <m3t/color_histograms.h>
#include <m3t/headless_c_api.h>
#include <m3t/link.h>
#include <m3t/optimizer.h>
#include <m3t/refiner.h>
#include <m3t/region_modality.h>
#include <m3t/region_model.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

static_assert(sizeof(std::string::size_type) == 8,
              "64-bit size_t required for portable model cache binary layout");
static_assert(sizeof(bool) == 1 && sizeof(int) == 4 && sizeof(float) == 4,
              "Standard scalar sizes required for portable model cache layout");
static_assert(sizeof(m3t::Transform3fA) == 64,
              "Expected 4x4 float Eigen::Affine3f layout");

namespace {

class MemoryColorCamera : public m3t::ColorCamera {
 public:
  MemoryColorCamera(const std::string &name, const m3t::Intrinsics &intr)
      : m3t::ColorCamera(name) {
    intrinsics_ = intr;
  }
  bool SetUp() override {
    set_up_ = true;
    return true;
  }
  bool UpdateImage(bool) override { return !image_.empty(); }
  void SetIntrinsics(const m3t::Intrinsics &intr) { intrinsics_ = intr; }
  void SetFrame(const cv::Mat &bgr) {
    image_ = bgr;
    set_camera2world_pose(m3t::Transform3fA::Identity());
  }
  void ClearFrame() { image_ = cv::Mat(); }
};

inline uint8_t ClampByte(int v) {
  return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

bool ValidateIntrinsics(const m3t_intrinsics_t *intr) {
  if (!intr) return false;
  return std::isfinite(intr->fx) && std::isfinite(intr->fy) &&
         std::isfinite(intr->cx) && std::isfinite(intr->cy) && intr->fx > 0.0f &&
         intr->fy > 0.0f && intr->width > 0 && intr->height > 0;
}

bool IsPowerOfTwoInRange(int32_t v, int32_t lo, int32_t hi) {
  return v >= lo && v <= hi && (v & (v - 1)) == 0;
}

bool ValidateProfile(const m3t_profile_t *p) {
  if (!p) return false;
  if (p->n_corr_iterations <= 0 || p->n_update_iterations <= 0 ||
      p->n_lines_max <= 0 || p->n_global_iterations < 0)
    return false;
  if (p->scales_count <= 0 || p->scales_count > M3T_MAX_SCALES) return false;
  for (int i = 0; i < p->scales_count; ++i) {
    if (p->scales[i] <= 0 || !std::isfinite(p->standard_deviations[i]) ||
        p->standard_deviations[i] <= 0.0f)
      return false;
  }
  if (!std::isfinite(p->max_considered_line_length) ||
      p->max_considered_line_length <= 0.0f ||
      !std::isfinite(p->unconsidered_line_length) ||
      p->unconsidered_line_length < 0.0f)
    return false;
  if (!std::isfinite(p->tikhonov_rotation) || p->tikhonov_rotation < 0.0f ||
      !std::isfinite(p->tikhonov_translation) || p->tikhonov_translation < 0.0f)
    return false;
  if (!std::isfinite(p->learning_rate_f) || p->learning_rate_f < 0.0f ||
      p->learning_rate_f > 1.0f || !std::isfinite(p->learning_rate_b) ||
      p->learning_rate_b < 0.0f || p->learning_rate_b > 1.0f)
    return false;
  if (!IsPowerOfTwoInRange(p->n_histogram_bins, 2, 64)) return false;
  return true;
}

bool ReadRowMajorPose(const float *mat16, m3t::Transform3fA *out) {
  if (!mat16 || !out) return false;
  Eigen::Matrix4f m;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      float v = mat16[r * 4 + c];
      if (!std::isfinite(v)) return false;
      m(r, c) = v;
    }
  }
  if (m.topLeftCorner<3, 3>().determinant() <= 0.0f) return false;
  m(3, 0) = 0.0f;
  m(3, 1) = 0.0f;
  m(3, 2) = 0.0f;
  m(3, 3) = 1.0f;
  out->matrix() = m;
  return true;
}

void WriteRowMajorPose(const m3t::Transform3fA &T, float *out16) {
  const Eigen::Matrix4f m = T.matrix();
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c) out16[r * 4 + c] = m(r, c);
}

bool BindImageAsBgr(const uint8_t *image_data, int32_t stride_bytes,
                    m3t_pixel_format_t format, int w, int h,
                    std::vector<uint8_t> *scratch, cv::Mat *out_bgr) {
  if (w <= 0 || h <= 0) return false;
  if (!image_data) {
    if (scratch->empty()) return false;
    *out_bgr = cv::Mat(h, w, CV_8UC3, scratch->data(), size_t(w) * 3);
    return true;
  }
  const auto fail = [&] {
    scratch->clear();
    return false;
  };
  if (format == M3T_PIXEL_BGR24) {
    const int min_stride = w * 3;
    const size_t stride =
        (stride_bytes <= 0) ? size_t(min_stride) : size_t(stride_bytes);
    if (stride < size_t(min_stride)) return fail();
    scratch->clear();
    *out_bgr =
        cv::Mat(h, w, CV_8UC3, const_cast<uint8_t *>(image_data), stride);
    return true;
  }

  scratch->resize(size_t(w) * size_t(h) * 3);
  uint8_t *dst = scratch->data();

  if (format == M3T_PIXEL_RGB24) {
    const int min_stride = w * 3;
    const size_t stride =
        (stride_bytes <= 0) ? size_t(min_stride) : size_t(stride_bytes);
    if (stride < size_t(min_stride)) return fail();
    for (int y = 0; y < h; ++y) {
      const uint8_t *src = image_data + size_t(y) * stride;
      uint8_t *out = dst + size_t(y) * size_t(w) * 3;
      for (int x = 0; x < w; ++x) {
        out[x * 3 + 0] = src[x * 3 + 2];
        out[x * 3 + 1] = src[x * 3 + 1];
        out[x * 3 + 2] = src[x * 3 + 0];
      }
    }
  } else if (format == M3T_PIXEL_RGBA32 || format == M3T_PIXEL_BGRA32) {
    const int min_stride = w * 4;
    const size_t stride =
        (stride_bytes <= 0) ? size_t(min_stride) : size_t(stride_bytes);
    if (stride < size_t(min_stride)) return fail();
    const int b_idx = (format == M3T_PIXEL_RGBA32) ? 2 : 0;
    const int r_idx = (format == M3T_PIXEL_RGBA32) ? 0 : 2;
    for (int y = 0; y < h; ++y) {
      const uint8_t *src = image_data + size_t(y) * stride;
      uint8_t *out = dst + size_t(y) * size_t(w) * 3;
      for (int x = 0; x < w; ++x) {
        out[x * 3 + 0] = src[x * 4 + b_idx];
        out[x * 3 + 1] = src[x * 4 + 1];
        out[x * 3 + 2] = src[x * 4 + r_idx];
      }
    }
  } else if (format == M3T_PIXEL_NV12) {
    if ((w & 1) != 0 || (h & 1) != 0) return fail();
    const size_t stride = (stride_bytes <= 0) ? size_t(w) : size_t(stride_bytes);
    if (stride < size_t(w)) return fail();
    const uint8_t *uv_plane = image_data + stride * size_t(h);
    for (int y = 0; y < h; ++y) {
      const uint8_t *y_row = image_data + size_t(y) * stride;
      const uint8_t *uv_row = uv_plane + size_t(y >> 1) * stride;
      uint8_t *out = dst + size_t(y) * size_t(w) * 3;
      for (int x = 0; x < w; ++x) {
        const int yv = int(y_row[x]);
        const int uv_off = x & ~1;
        const int u = int(uv_row[uv_off]) - 128;
        const int v = int(uv_row[uv_off + 1]) - 128;
        // BT.601 video-range YUV to BGR (matches Camera2 / MediaFoundation / OpenCV NV12).
        const int c = yv - 16;
        const int r = (298 * c + 409 * v + 128) >> 8;
        const int g = (298 * c - 100 * u - 208 * v + 128) >> 8;
        const int b = (298 * c + 516 * u + 128) >> 8;
        out[x * 3 + 0] = ClampByte(b);
        out[x * 3 + 1] = ClampByte(g);
        out[x * 3 + 2] = ClampByte(r);
      }
    }
  } else {
    return fail();
  }

  *out_bgr = cv::Mat(h, w, CV_8UC3, dst, size_t(w) * 3);
  return true;
}

void ComputeDiagnostics(const m3t::Body &body, const MemoryColorCamera &cam,
                        const m3t::RegionModel &model,
                        const m3t::RegionModality &mod,
                        const m3t::ColorHistograms &hist,
                        m3t_diagnostics_t *out) {
  std::memset(out, 0, sizeof(*out));
  out->resid_px = 99.0f;

  // Unregularized Hessian (M3T stores negative-definite log-posterior Hessian).
  const Eigen::Matrix<double, 6, 6> info = (-mod.hessian()).cast<double>();
  const Eigen::Matrix<double, 6, 6> sym = 0.5 * (info + info.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> er(sym.topLeftCorner<3, 3>());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> et(
      sym.bottomRightCorner<3, 3>());
  out->hessian_rot_min_eig = float(er.eigenvalues()(0));
  out->hessian_trans_min_eig = float(et.eigenvalues()(0));
  out->grad_norm = mod.gradient().norm();

  const m3t::Transform3fA b2c = cam.world2camera_pose() * body.body2world_pose();
  const m3t::RegionModel::View *view = nullptr;
  if (!model.GetClosestView(b2c, &view) || !view) return;

  const auto &intr = cam.intrinsics();
  const cv::Mat &img = cam.image();
  const int n_pts =
      std::min(int(view->data_points.size()), mod.n_lines_max());
  out->total_lines = n_pts;
  if (n_pts <= 0 || img.empty()) return;

  int n_valid = 0;
  int n_contrast = 0;
  double sep_sum = 0.0;
  std::vector<float> shifts;
  shifts.reserve(size_t(n_pts));
  const Eigen::Matrix3f R = b2c.rotation();

  for (int i = 0; i < n_pts; ++i) {
    const auto &dp = view->data_points[i];
    const Eigen::Vector3f pc = b2c * dp.center_f_body;
    if (pc.z() <= 0.05f) continue;
    const float u = pc.x() * intr.fu / pc.z() + intr.ppu;
    const float v = pc.y() * intr.fv / pc.z() + intr.ppv;
    if (u < 10.0f || u >= float(intr.width - 10) || v < 10.0f ||
        v >= float(intr.height - 10))
      continue;
    const Eigen::Vector3f nc = R * dp.normal_f_body;
    const float nn = std::hypot(nc.x(), nc.y());
    if (nn < 1e-4f) continue;
    const float nu = nc.x() / nn;
    const float nv = nc.y() / nn;

    float p_in = 0.0f;
    float p_out = 0.0f;
    int c_in = 0;
    int c_out = 0;
    float probs[17];
    bool ok_line = true;
    for (int k = -8; k <= 8; ++k) {
      const int iu = int(std::lround(u + float(k) * nu));
      const int iv = int(std::lround(v + float(k) * nv));
      if (iu < 0 || iu >= intr.width || iv < 0 || iv >= intr.height) {
        ok_line = false;
        break;
      }
      float pf = 0.5f;
      float pb = 0.5f;
      hist.GetProbabilities(img.at<cv::Vec3b>(iv, iu), &pf, &pb);
      const float post = pf / std::max(pf + pb, 1e-6f);
      probs[k + 8] = post;
      if (k >= -6 && k <= -2) {
        p_in += post;
        ++c_in;
      }
      if (k >= 2 && k <= 6) {
        p_out += post;
        ++c_out;
      }
    }
    if (!ok_line || c_in == 0 || c_out == 0) continue;

    ++n_valid;
    p_in /= float(c_in);
    p_out /= float(c_out);
    sep_sum += double(p_in - p_out);
    if (p_in > 0.55f && p_out < 0.45f) ++n_contrast;

    float best_score = -1e9f;
    float best_shift = 0.0f;
    for (int sh = -5; sh <= 5; ++sh) {
      float lsum = 0.0f;
      float rsum = 0.0f;
      for (int d = 1; d <= 3; ++d) {
        lsum += probs[8 + sh - d];
        rsum += probs[8 + sh + d];
      }
      const float sc = lsum - rsum;
      if (sc > best_score) {
        best_score = sc;
        best_shift = float(sh);
      }
    }
    shifts.push_back(std::abs(best_shift));
  }

  out->valid_lines = n_valid;
  out->coverage = float(n_valid) / float(n_pts);
  if (n_valid > 0) {
    out->mean_fg_sep = float(sep_sum / double(n_valid));
    out->contour_contrast = float(n_contrast) / float(n_valid);
  }
  if (!shifts.empty()) {
    auto mid = shifts.begin() + shifts.size() / 2;
    std::nth_element(shifts.begin(), mid, shifts.end());
    out->resid_px = *mid;
  }
}

void ApplyProfileToModality(const m3t_profile_t &p,
                            m3t::RegionModality *mod) {
  mod->set_display_visualization(false);
  mod->set_n_lines_max(p.n_lines_max);
  mod->set_n_global_iterations(p.n_global_iterations);
  mod->set_max_considered_line_length(p.max_considered_line_length);
  mod->set_unconsidered_line_length(p.unconsidered_line_length);
  std::vector<int> scales(p.scales, p.scales + p.scales_count);
  std::vector<float> stds(p.standard_deviations,
                          p.standard_deviations + p.scales_count);
  mod->set_scales(scales);
  mod->set_standard_deviations(stds);
}

}  // namespace

struct m3t_session_t {
  std::shared_ptr<m3t::Body> body;
  std::shared_ptr<m3t::RegionModel> model;
  std::shared_ptr<MemoryColorCamera> cam;

  // Live tracking objects (histograms updated ONLY via m3t_commit_histograms).
  std::shared_ptr<m3t::ColorHistograms> track_hist;
  std::shared_ptr<m3t::RegionModality> track_mod;
  std::shared_ptr<m3t::Link> track_link;
  std::shared_ptr<m3t::Optimizer> track_opt;

  // Isolated acquisition objects (temporary histograms; never corrupts track_hist).
  std::shared_ptr<m3t::ColorHistograms> acq_hist;
  std::shared_ptr<m3t::RegionModality> acq_mod;
  std::shared_ptr<m3t::Link> acq_link;
  std::shared_ptr<m3t::Optimizer> acq_opt;
  std::shared_ptr<m3t::Refiner> refiner;

  m3t_intrinsics_t intrinsics{};
  m3t_profile_t profile{};
  m3t::Transform3fA last_cam_from_geom{m3t::Transform3fA::Identity()};
  bool has_last_pose = false;
  bool histograms_initialized = false;
  int track_iteration = 0;
  std::vector<uint8_t> bgr_scratch;

  bool RebuildPipelines(bool preserve_histograms) {
    const bool keep_hist =
        preserve_histograms && histograms_initialized && track_hist &&
        track_hist->n_bins() == profile.n_histogram_bins;

    if (!keep_hist) {
      track_hist = std::make_shared<m3t::ColorHistograms>(
          "track_hist", profile.n_histogram_bins, profile.learning_rate_f,
          profile.learning_rate_b);
      if (!track_hist->SetUp()) return false;
      histograms_initialized = false;
      track_iteration = 0;
    } else {
      track_hist->set_learning_rate_f(profile.learning_rate_f);
      track_hist->set_learning_rate_b(profile.learning_rate_b);
    }

    track_mod =
        std::make_shared<m3t::RegionModality>("track_region", body, cam, model);
    track_mod->UseSharedColorHistograms(track_hist);
    ApplyProfileToModality(profile, track_mod.get());
    if (!track_mod->SetUp()) return false;

    track_link = std::make_shared<m3t::Link>("track_link", body);
    track_link->AddModality(track_mod);
    if (!track_link->SetUp()) return false;

    track_opt = std::make_shared<m3t::Optimizer>(
        "track_opt", track_link, profile.tikhonov_rotation,
        profile.tikhonov_translation);
    if (!track_opt->SetUp()) return false;

    // Isolated acquisition pipeline.
    acq_hist = std::make_shared<m3t::ColorHistograms>(
        "acq_hist", profile.n_histogram_bins, profile.learning_rate_f,
        profile.learning_rate_b);
    if (!acq_hist->SetUp()) return false;

    acq_mod =
        std::make_shared<m3t::RegionModality>("acq_region", body, cam, model);
    acq_mod->UseSharedColorHistograms(acq_hist);
    ApplyProfileToModality(profile, acq_mod.get());
    if (!acq_mod->SetUp()) return false;

    acq_link = std::make_shared<m3t::Link>("acq_link", body);
    acq_link->AddModality(acq_mod);
    if (!acq_link->SetUp()) return false;

    acq_opt = std::make_shared<m3t::Optimizer>(
        "acq_opt", acq_link, profile.tikhonov_rotation,
        profile.tikhonov_translation);
    if (!acq_opt->SetUp()) return false;

    refiner = std::make_shared<m3t::Refiner>(
        "refiner", profile.n_corr_iterations, profile.n_update_iterations, 0);
    refiner->AddOptimizer(acq_opt);
    if (!refiner->SetUp(false)) return false;

    return true;
  }
};

extern "C" {

M3T_C_API int32_t m3t_abi_version(void) { return M3T_C_API_VERSION; }

M3T_C_API void m3t_default_profile(m3t_profile_t *out_profile) {
  if (!out_profile) return;
  std::memset(out_profile, 0, sizeof(*out_profile));
  out_profile->n_corr_iterations = 5;
  out_profile->n_update_iterations = 2;
  out_profile->n_lines_max = 200;
  out_profile->n_global_iterations = 1;
  out_profile->scales_count = 4;
  out_profile->scales[0] = 6;
  out_profile->scales[1] = 4;
  out_profile->scales[2] = 2;
  out_profile->scales[3] = 1;
  out_profile->standard_deviations[0] = 15.0f;
  out_profile->standard_deviations[1] = 5.0f;
  out_profile->standard_deviations[2] = 3.5f;
  out_profile->standard_deviations[3] = 1.5f;
  out_profile->max_considered_line_length = 20.0f;
  out_profile->unconsidered_line_length = 0.5f;
  out_profile->tikhonov_rotation = 1000.0f;
  out_profile->tikhonov_translation = 30000.0f;
  out_profile->learning_rate_f = 0.2f;
  out_profile->learning_rate_b = 0.2f;
  out_profile->n_histogram_bins = 16;
}

M3T_C_API void m3t_wide_profile(m3t_profile_t *out_profile) {
  if (!out_profile) return;
  std::memset(out_profile, 0, sizeof(*out_profile));
  out_profile->n_corr_iterations = 8;
  out_profile->n_update_iterations = 2;
  out_profile->n_lines_max = 200;
  out_profile->n_global_iterations = 2;
  out_profile->scales_count = 8;
  const int32_t sc[8] = {18, 14, 10, 7, 5, 3, 2, 1};
  const float sd[8] = {35.0f, 25.0f, 18.0f, 12.0f, 8.0f, 5.0f, 3.0f, 1.5f};
  for (int i = 0; i < 8; ++i) {
    out_profile->scales[i] = sc[i];
    out_profile->standard_deviations[i] = sd[i];
  }
  out_profile->max_considered_line_length = 45.0f;
  out_profile->unconsidered_line_length = 0.5f;
  out_profile->tikhonov_rotation = 400.0f;
  out_profile->tikhonov_translation = 4000.0f;
  out_profile->learning_rate_f = 0.2f;
  out_profile->learning_rate_b = 0.2f;
  out_profile->n_histogram_bins = 16;
}

M3T_C_API m3t_status_t m3t_create(const char *region_model_path,
                                  const m3t_intrinsics_t *intrinsics,
                                  const m3t_profile_t *profile,
                                  m3t_handle_t *out_handle) {
  if (!out_handle) return M3T_ERR_INVALID_ARG;
  *out_handle = nullptr;
  if (!region_model_path || region_model_path[0] == '\0' ||
      !ValidateIntrinsics(intrinsics))
    return M3T_ERR_INVALID_ARG;

  m3t_profile_t eff_profile{};
  if (profile) {
    if (!ValidateProfile(profile)) return M3T_ERR_INVALID_ARG;
    eff_profile = *profile;
  } else {
    m3t_default_profile(&eff_profile);
  }

  try {
    auto session = std::make_unique<m3t_session_t>();
    session->intrinsics = *intrinsics;
    session->profile = eff_profile;

    session->body = std::make_shared<m3t::Body>(
        "body", std::filesystem::path{}, 1.0f, true, true,
        m3t::Transform3fA::Identity());
    if (!session->body->SetUp()) return M3T_ERR_SETUP_FAILED;

    session->model = std::make_shared<m3t::RegionModel>(
        "region_model", session->body,
        std::filesystem::u8path(region_model_path));
    session->model->set_load_only(true);
    if (!session->model->SetUp()) return M3T_ERR_LOAD_FAILED;

    m3t::Intrinsics m3t_intr{intrinsics->fx, intrinsics->fy,    intrinsics->cx,
                             intrinsics->cy, intrinsics->width, intrinsics->height};
    session->cam = std::make_shared<MemoryColorCamera>("color_cam", m3t_intr);
    if (!session->cam->SetUp()) return M3T_ERR_SETUP_FAILED;

    if (!session->RebuildPipelines(false)) return M3T_ERR_SETUP_FAILED;

    *out_handle = session.release();
    return M3T_OK;
  } catch (...) {
    return M3T_ERR_RUNTIME;
  }
}

M3T_C_API m3t_status_t m3t_get_model_info(m3t_handle_t handle,
                                          m3t_model_info_t *out_info) {
  if (!handle || !out_info) return M3T_ERR_INVALID_ARG;
  std::memset(out_info, 0, sizeof(*out_info));
  out_info->maximum_body_diameter = handle->body->maximum_body_diameter();
  out_info->max_contour_length = handle->model->max_contour_length();
  out_info->sphere_radius = handle->model->sphere_radius();
  out_info->n_divides = handle->model->n_divides();
  out_info->n_views = int32_t(handle->model->n_views());
  out_info->n_points = handle->model->n_points();
  WriteRowMajorPose(handle->body->geometry2body_pose(),
                    out_info->geometry2body_row_major_16);
  return M3T_OK;
}

M3T_C_API m3t_status_t m3t_set_intrinsics(m3t_handle_t handle,
                                          const m3t_intrinsics_t *intrinsics) {
  if (!handle || !ValidateIntrinsics(intrinsics)) return M3T_ERR_INVALID_ARG;
  try {
    handle->intrinsics = *intrinsics;
    handle->bgr_scratch.clear();
    m3t::Intrinsics m3t_intr{intrinsics->fx, intrinsics->fy,    intrinsics->cx,
                             intrinsics->cy, intrinsics->width, intrinsics->height};
    handle->cam->SetIntrinsics(m3t_intr);
    return handle->RebuildPipelines(true) ? M3T_OK : M3T_ERR_SETUP_FAILED;
  } catch (...) {
    return M3T_ERR_RUNTIME;
  }
}

M3T_C_API m3t_status_t m3t_set_profile(m3t_handle_t handle,
                                       const m3t_profile_t *profile) {
  if (!handle || !ValidateProfile(profile)) return M3T_ERR_INVALID_ARG;
  try {
    handle->profile = *profile;
    return handle->RebuildPipelines(true) ? M3T_OK : M3T_ERR_SETUP_FAILED;
  } catch (...) {
    return M3T_ERR_RUNTIME;
  }
}

M3T_C_API m3t_status_t m3t_acquire(m3t_handle_t handle,
                                   const uint8_t *image_data,
                                   int32_t stride_bytes,
                                   m3t_pixel_format_t format,
                                   float *inout_cam_from_geom_row_major_16,
                                   m3t_diagnostics_t *out_diag) {
  if (!handle || !image_data || !inout_cam_from_geom_row_major_16)
    return M3T_ERR_INVALID_ARG;
  m3t::Transform3fA T_cam_geom;
  if (!ReadRowMajorPose(inout_cam_from_geom_row_major_16, &T_cam_geom))
    return M3T_ERR_INVALID_ARG;

  try {
    cv::Mat bgr;
    if (!BindImageAsBgr(image_data, stride_bytes, format,
                        handle->intrinsics.width, handle->intrinsics.height,
                        &handle->bgr_scratch, &bgr))
      return M3T_ERR_INVALID_ARG;

    handle->cam->SetFrame(bgr);
    handle->body->set_body2world_pose(
        T_cam_geom * handle->body->geometry2body_pose().inverse());

    if (!handle->refiner->RefinePoses({"acq_opt"})) {
      handle->cam->ClearFrame();
      return M3T_ERR_RUNTIME;
    }

    if (out_diag) {
      const int last_ci = handle->profile.n_corr_iterations - 1;
      handle->acq_mod->CalculateCorrespondences(0, last_ci);
      handle->acq_mod->CalculateGradientAndHessian(0, last_ci, 0);
      ComputeDiagnostics(*handle->body, *handle->cam, *handle->model,
                         *handle->acq_mod, *handle->acq_hist, out_diag);
    }

    handle->last_cam_from_geom = handle->body->geometry2world_pose();
    handle->has_last_pose = true;
    WriteRowMajorPose(handle->last_cam_from_geom,
                      inout_cam_from_geom_row_major_16);
    handle->cam->ClearFrame();
    return M3T_OK;
  } catch (...) {
    handle->cam->ClearFrame();
    return M3T_ERR_RUNTIME;
  }
}

M3T_C_API m3t_status_t m3t_track_step(m3t_handle_t handle,
                                      const uint8_t *image_data,
                                      int32_t stride_bytes,
                                      m3t_pixel_format_t format,
                                      float *inout_cam_from_geom_row_major_16,
                                      m3t_diagnostics_t *out_diag) {
  if (!handle || !image_data || !inout_cam_from_geom_row_major_16)
    return M3T_ERR_INVALID_ARG;
  if (!handle->histograms_initialized) return M3T_ERR_NOT_INITIALIZED;
  m3t::Transform3fA T_cam_geom;
  if (!ReadRowMajorPose(inout_cam_from_geom_row_major_16, &T_cam_geom))
    return M3T_ERR_INVALID_ARG;

  try {
    cv::Mat bgr;
    if (!BindImageAsBgr(image_data, stride_bytes, format,
                        handle->intrinsics.width, handle->intrinsics.height,
                        &handle->bgr_scratch, &bgr))
      return M3T_ERR_INVALID_ARG;

    handle->cam->SetFrame(bgr);
    handle->body->set_body2world_pose(
        T_cam_geom * handle->body->geometry2body_pose().inverse());

    const int iter = handle->track_iteration;
    for (int ci = 0; ci < handle->profile.n_corr_iterations; ++ci) {
      if (!handle->track_mod->CalculateCorrespondences(iter, ci)) {
        handle->cam->ClearFrame();
        return M3T_ERR_RUNTIME;
      }
      for (int ui = 0; ui < handle->profile.n_update_iterations; ++ui) {
        if (!handle->track_mod->CalculateGradientAndHessian(iter, ci, ui) ||
            !handle->track_opt->CalculateOptimization(iter, ci, ui)) {
          handle->cam->ClearFrame();
          return M3T_ERR_RUNTIME;
        }
      }
    }

    if (out_diag) {
      ComputeDiagnostics(*handle->body, *handle->cam, *handle->model,
                         *handle->track_mod, *handle->track_hist, out_diag);
    }

    handle->last_cam_from_geom = handle->body->geometry2world_pose();
    handle->has_last_pose = true;
    handle->track_iteration++;
    WriteRowMajorPose(handle->last_cam_from_geom,
                      inout_cam_from_geom_row_major_16);
    handle->cam->ClearFrame();
    return M3T_OK;
  } catch (...) {
    handle->cam->ClearFrame();
    return M3T_ERR_RUNTIME;
  }
}

M3T_C_API m3t_status_t m3t_commit_histograms(
    m3t_handle_t handle, const uint8_t *image_data, int32_t stride_bytes,
    m3t_pixel_format_t format, const float *cam_from_geom_row_major_16,
    int32_t reinitialize) {
  if (!handle || (!image_data && handle->bgr_scratch.empty()))
    return M3T_ERR_INVALID_ARG;
  if (!reinitialize && !handle->histograms_initialized)
    return M3T_ERR_NOT_INITIALIZED;

  m3t::Transform3fA T_cam_geom;
  if (cam_from_geom_row_major_16) {
    if (!ReadRowMajorPose(cam_from_geom_row_major_16, &T_cam_geom))
      return M3T_ERR_INVALID_ARG;
  } else if (handle->has_last_pose) {
    T_cam_geom = handle->last_cam_from_geom;
  } else {
    return M3T_ERR_NOT_INITIALIZED;
  }

  try {
    cv::Mat bgr;
    if (!BindImageAsBgr(image_data, stride_bytes, format,
                        handle->intrinsics.width, handle->intrinsics.height,
                        &handle->bgr_scratch, &bgr))
      return M3T_ERR_INVALID_ARG;

    handle->cam->SetFrame(bgr);
    handle->body->set_body2world_pose(
        T_cam_geom * handle->body->geometry2body_pose().inverse());

    bool ok = false;
    if (reinitialize) {
      ok = handle->track_hist->ClearMemory() &&
           handle->track_mod->StartModality(0, 0) &&
           handle->track_hist->InitializeHistograms();
      if (ok) {
        handle->histograms_initialized = true;
        handle->track_iteration = 1;
      }
    } else {
      ok = handle->track_hist->ClearMemory() &&
           handle->track_mod->CalculateResults(handle->track_iteration) &&
           handle->track_hist->UpdateHistograms();
    }

    handle->cam->ClearFrame();
    return ok ? M3T_OK : M3T_ERR_RUNTIME;
  } catch (...) {
    handle->cam->ClearFrame();
    return M3T_ERR_RUNTIME;
  }
}

M3T_C_API void m3t_destroy(m3t_handle_t handle) { delete handle; }

}  // extern "C"

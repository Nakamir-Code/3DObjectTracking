// SPDX-License-Identifier: MIT
// Dead-path renderer stubs for headless tracking builds without OpenGL/GLFW/GLEW.
#include <m3t/normal_renderer.h>
#include <m3t/renderer.h>
#include <m3t/renderer_geometry.h>
#include <m3t/silhouette_renderer.h>

namespace m3t {

int RendererGeometry::n_instances_ = 0;
RendererGeometry::RendererGeometry(const std::string &name) : name_{name} {}
RendererGeometry::~RendererGeometry() = default;
bool RendererGeometry::SetUp() { return false; }
bool RendererGeometry::AddBody(const std::shared_ptr<Body> &) { return false; }
bool RendererGeometry::DeleteBody(const std::string &) { return false; }
void RendererGeometry::ClearBodies() {}
bool RendererGeometry::MakeContextCurrent() { return false; }
bool RendererGeometry::DetachContext() { return false; }
const std::string &RendererGeometry::name() const { return name_; }
const std::vector<std::shared_ptr<Body>> &RendererGeometry::body_ptrs() const {
  return body_ptrs_;
}
const std::vector<RendererGeometry::RenderDataBody> &
RendererGeometry::render_data_bodies() const {
  return render_data_bodies_;
}
bool RendererGeometry::set_up() const { return false; }

Renderer::Renderer(const std::string &name,
                   const std::shared_ptr<RendererGeometry> &rg,
                   const Transform3fA &pose, const Intrinsics &intr,
                   float z_min, float z_max)
    : name_{name},
      renderer_geometry_ptr_{rg},
      world2camera_pose_{pose},
      camera2world_pose_{pose.inverse()},
      intrinsics_{intr},
      z_min_{z_min},
      z_max_{z_max} {}
Renderer::Renderer(const std::string &name,
                   const std::shared_ptr<RendererGeometry> &rg,
                   const std::shared_ptr<Camera> &cam, float z_min, float z_max)
    : name_{name},
      renderer_geometry_ptr_{rg},
      camera_ptr_{cam},
      z_min_{z_min},
      z_max_{z_max} {}
Renderer::Renderer(const std::string &name, const std::filesystem::path &mp,
                   const std::shared_ptr<RendererGeometry> &rg,
                   const std::shared_ptr<Camera> &cam)
    : name_{name},
      metafile_path_{mp},
      renderer_geometry_ptr_{rg},
      camera_ptr_{cam} {}
void Renderer::set_camera2world_pose(const Transform3fA &p) {
  camera2world_pose_ = p;
  world2camera_pose_ = p.inverse();
}
void Renderer::set_world2camera_pose(const Transform3fA &p) {
  world2camera_pose_ = p;
  camera2world_pose_ = p.inverse();
}
void Renderer::set_z_min(float z) { z_min_ = z; }
void Renderer::set_z_max(float z) { z_max_ = z; }
const std::string &Renderer::name() const { return name_; }
const std::filesystem::path &Renderer::metafile_path() const {
  return metafile_path_;
}
const Transform3fA &Renderer::world2camera_pose() const {
  return world2camera_pose_;
}
const Transform3fA &Renderer::camera2world_pose() const {
  return camera2world_pose_;
}
const std::shared_ptr<Camera> &Renderer::camera_ptr() const {
  return camera_ptr_;
}
const std::shared_ptr<RendererGeometry> &Renderer::renderer_geometry_ptr()
    const {
  return renderer_geometry_ptr_;
}
const Intrinsics &Renderer::intrinsics() const { return intrinsics_; }
float Renderer::z_min() const { return z_min_; }
float Renderer::z_max() const { return z_max_; }
bool Renderer::set_up() const { return false; }
const std::vector<std::shared_ptr<Body>> &Renderer::referenced_body_ptrs()
    const {
  static const std::vector<std::shared_ptr<Body>> kEmpty;
  return kEmpty;
}

FullRenderer::FullRenderer(const std::string &n,
                           const std::shared_ptr<RendererGeometry> &rg,
                           const Transform3fA &p, const Intrinsics &i, float zn,
                           float zx)
    : Renderer(n, rg, p, i, zn, zx) {}
FullRenderer::FullRenderer(const std::string &n,
                           const std::shared_ptr<RendererGeometry> &rg,
                           const std::shared_ptr<Camera> &c, float zn, float zx)
    : Renderer(n, rg, c, zn, zx) {}
FullRenderer::FullRenderer(const std::string &n,
                           const std::filesystem::path &mp,
                           const std::shared_ptr<RendererGeometry> &rg,
                           const std::shared_ptr<Camera> &c)
    : Renderer(n, mp, rg, c) {}

FocusedRenderer::FocusedRenderer(const std::string &n,
                                 const std::shared_ptr<RendererGeometry> &rg,
                                 const Transform3fA &p, const Intrinsics &i,
                                 int isz, float zn, float zx)
    : Renderer(n, rg, p, i, zn, zx), image_size_{isz} {}
FocusedRenderer::FocusedRenderer(const std::string &n,
                                 const std::shared_ptr<RendererGeometry> &rg,
                                 const std::shared_ptr<Camera> &c, int isz,
                                 float zn, float zx)
    : Renderer(n, rg, c, zn, zx), image_size_{isz} {}
FocusedRenderer::FocusedRenderer(const std::string &n,
                                 const std::filesystem::path &mp,
                                 const std::shared_ptr<RendererGeometry> &rg,
                                 const std::shared_ptr<Camera> &c)
    : Renderer(n, mp, rg, c) {}
bool FocusedRenderer::IsBodyReferenced(const std::string &) const {
  return false;
}
bool FocusedRenderer::IsBodyVisible(const std::string &) const { return false; }
const std::vector<std::shared_ptr<Body>> &
FocusedRenderer::referenced_body_ptrs() const {
  return referenced_body_ptrs_;
}
int FocusedRenderer::image_size() const { return image_size_; }
float FocusedRenderer::corner_u() const { return corner_u_; }
float FocusedRenderer::corner_v() const { return corner_v_; }
float FocusedRenderer::scale() const { return scale_; }

FullDepthRenderer::FullDepthRenderer(
    const std::string &n, const std::shared_ptr<RendererGeometry> &rg,
    const Transform3fA &p, const Intrinsics &i, float zn, float zx)
    : FullRenderer(n, rg, p, i, zn, zx) {}
FullDepthRenderer::FullDepthRenderer(
    const std::string &n, const std::shared_ptr<RendererGeometry> &rg,
    const std::shared_ptr<Camera> &c, float zn, float zx)
    : FullRenderer(n, rg, c, zn, zx) {}
FullDepthRenderer::FullDepthRenderer(
    const std::string &n, const std::filesystem::path &mp,
    const std::shared_ptr<RendererGeometry> &rg,
    const std::shared_ptr<Camera> &c)
    : FullRenderer(n, mp, rg, c) {}
cv::Mat FullDepthRenderer::NormalizedDepthImage(float, float) const {
  return {};
}
const cv::Mat &FullDepthRenderer::depth_image() const { return depth_image_; }
float FullDepthRenderer::Depth(ushort) const { return 0.0f; }
float FullDepthRenderer::Depth(const cv::Point2i &) const { return 0.0f; }
ushort FullDepthRenderer::DepthImageValue(const cv::Point2i &) const {
  return 0;
}
Eigen::Vector3f FullDepthRenderer::PointVector(const cv::Point2i &) const {
  return Eigen::Vector3f::Zero();
}

FocusedDepthRenderer::FocusedDepthRenderer(
    const std::string &n, const std::shared_ptr<RendererGeometry> &rg,
    const Transform3fA &p, const Intrinsics &i, int isz, float zn, float zx)
    : FocusedRenderer(n, rg, p, i, isz, zn, zx) {}
FocusedDepthRenderer::FocusedDepthRenderer(
    const std::string &n, const std::shared_ptr<RendererGeometry> &rg,
    const std::shared_ptr<Camera> &c, int isz, float zn, float zx)
    : FocusedRenderer(n, rg, c, isz, zn, zx) {}
FocusedDepthRenderer::FocusedDepthRenderer(
    const std::string &n, const std::filesystem::path &mp,
    const std::shared_ptr<RendererGeometry> &rg,
    const std::shared_ptr<Camera> &c)
    : FocusedRenderer(n, mp, rg, c) {}
cv::Mat FocusedDepthRenderer::NormalizedFocusedDepthImage(float, float) const {
  return {};
}
const cv::Mat &FocusedDepthRenderer::focused_depth_image() const {
  return focused_depth_image_;
}
float FocusedDepthRenderer::Depth(ushort) const { return 0.0f; }
float FocusedDepthRenderer::Depth(const cv::Point2i &) const { return 0.0f; }
ushort FocusedDepthRenderer::DepthImageValue(const cv::Point2i &) const {
  return 0;
}
Eigen::Vector3f FocusedDepthRenderer::PointVector(const cv::Point2i &) const {
  return Eigen::Vector3f::Zero();
}

NormalRendererCore::~NormalRendererCore() = default;
FullNormalRenderer::FullNormalRenderer(
    const std::string &n, const std::shared_ptr<RendererGeometry> &rg,
    const Transform3fA &p, const Intrinsics &i, float zn, float zx)
    : FullDepthRenderer(n, rg, p, i, zn, zx) {}
bool FullNormalRenderer::SetUp() { return false; }
bool FullNormalRenderer::StartRendering() { return false; }
bool FullNormalRenderer::FetchNormalImage() { return false; }
bool FullNormalRenderer::FetchDepthImage() { return false; }
const cv::Mat &FullNormalRenderer::normal_image() const {
  return normal_image_;
}
Eigen::Vector3f FullNormalRenderer::NormalVector(cv::Vec4b) const {
  return Eigen::Vector3f::Zero();
}
Eigen::Vector3f FullNormalRenderer::NormalVector(const cv::Point2i &) const {
  return Eigen::Vector3f::Zero();
}
cv::Vec4b FullNormalRenderer::NormalImageValue(const cv::Point2i &) const {
  return {};
}

SilhouetteRendererCore::~SilhouetteRendererCore() = default;
FullSilhouetteRenderer::FullSilhouetteRenderer(
    const std::string &n, const std::shared_ptr<RendererGeometry> &rg,
    const Transform3fA &p, const Intrinsics &i, IDType idt, float zn, float zx)
    : FullDepthRenderer(n, rg, p, i, zn, zx), id_type_{idt} {}
bool FullSilhouetteRenderer::SetUp() { return false; }
bool FullSilhouetteRenderer::StartRendering() { return false; }
bool FullSilhouetteRenderer::FetchSilhouetteImage() { return false; }
bool FullSilhouetteRenderer::FetchDepthImage() { return false; }
IDType FullSilhouetteRenderer::id_type() const { return id_type_; }
const cv::Mat &FullSilhouetteRenderer::silhouette_image() const {
  return silhouette_image_;
}
uchar FullSilhouetteRenderer::SilhouetteValue(const cv::Point2i &) const {
  return 0;
}

FocusedSilhouetteRenderer::FocusedSilhouetteRenderer(
    const std::string &n, const std::shared_ptr<RendererGeometry> &rg,
    const Transform3fA &p, const Intrinsics &i, IDType idt, int isz, float zn,
    float zx)
    : FocusedDepthRenderer(n, rg, p, i, isz, zn, zx), id_type_{idt} {}
bool FocusedSilhouetteRenderer::SetUp() { return false; }
bool FocusedSilhouetteRenderer::StartRendering() { return false; }
bool FocusedSilhouetteRenderer::FetchSilhouetteImage() { return false; }
bool FocusedSilhouetteRenderer::FetchDepthImage() { return false; }
IDType FocusedSilhouetteRenderer::id_type() const { return id_type_; }
const cv::Mat &FocusedSilhouetteRenderer::focused_silhouette_image() const {
  return focused_silhouette_image_;
}
uchar FocusedSilhouetteRenderer::SilhouetteValue(const cv::Point2i &) const {
  return 0;
}

}  // namespace m3t

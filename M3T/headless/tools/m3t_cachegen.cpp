// SPDX-License-Identifier: MIT
// Offline model cache generator for M3T RegionModel (and optional DepthModel).
#include <m3t/body.h>
#include <m3t/depth_model.h>
#include <m3t/region_model.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

namespace {

void PrintUsage() {
  std::cerr
      << "Usage: m3t_cachegen --obj <mesh.obj> --out-region <region.bin>\n"
      << "       [--out-depth <depth.bin>] [--name <body_name>]\n"
      << "       [--unit-in-meter <1.0>] [--center <cx> <cy> <cz>]\n"
      << "       [--sphere-radius <auto>] [--subdiv <3>] [--points <200>]\n"
      << "       [--image-size <2000>] [--max-radius-depth-offset <0.05>]\n"
      << "       [--stride-depth-offset <0.002>]\n";
}

}  // namespace

int main(int argc, char **argv) {
  std::filesystem::path obj_path;
  std::filesystem::path out_region;
  std::filesystem::path out_depth;
  std::string name = "body";
  float unit_in_meter = 1.0f;
  bool has_center = false;
  float cx = 0.0f, cy = 0.0f, cz = 0.0f;
  float sphere_radius = 0.0f;
  int subdiv = 3;
  int n_points = 200;
  int image_size = 2000;
  float max_rad_do = 0.05f;
  float stride_do = 0.002f;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto need = [&](int n) -> bool {
      if (i + n >= argc) {
        std::cerr << "Missing value for " << arg << "\n";
        return false;
      }
      return true;
    };
    if (arg == "--obj" && need(1)) {
      obj_path = argv[++i];
    } else if (arg == "--out-region" && need(1)) {
      out_region = argv[++i];
    } else if (arg == "--out-depth" && need(1)) {
      out_depth = argv[++i];
    } else if (arg == "--name" && need(1)) {
      name = argv[++i];
    } else if (arg == "--unit-in-meter" && need(1)) {
      unit_in_meter = std::stof(argv[++i]);
    } else if (arg == "--center" && need(3)) {
      has_center = true;
      cx = std::stof(argv[++i]);
      cy = std::stof(argv[++i]);
      cz = std::stof(argv[++i]);
    } else if (arg == "--sphere-radius" && need(1)) {
      sphere_radius = std::stof(argv[++i]);
    } else if (arg == "--subdiv" && need(1)) {
      subdiv = std::stoi(argv[++i]);
    } else if (arg == "--points" && need(1)) {
      n_points = std::stoi(argv[++i]);
    } else if (arg == "--image-size" && need(1)) {
      image_size = std::stoi(argv[++i]);
    } else if (arg == "--max-radius-depth-offset" && need(1)) {
      max_rad_do = std::stof(argv[++i]);
    } else if (arg == "--stride-depth-offset" && need(1)) {
      stride_do = std::stof(argv[++i]);
    } else if (arg == "-h" || arg == "--help") {
      PrintUsage();
      return 0;
    } else {
      std::cerr << "Unknown argument: " << arg << "\n";
      PrintUsage();
      return 1;
    }
  }

  if (obj_path.empty() || out_region.empty()) {
    PrintUsage();
    return 1;
  }

  // Load uncentered body first if center wasn't provided to compute bounding-box center.
  m3t::Transform3fA geom2body = m3t::Transform3fA::Identity();
  if (!has_center) {
    auto probe = std::make_shared<m3t::Body>(name, obj_path, unit_in_meter, true,
                                             true, geom2body);
    if (!probe->SetUp() || probe->vertices().empty()) {
      std::cerr << "Failed to load mesh: " << obj_path << "\n";
      return 2;
    }
    Eigen::Vector3f bmin = probe->vertices()[0];
    Eigen::Vector3f bmax = probe->vertices()[0];
    for (const auto &v : probe->vertices()) {
      bmin = bmin.cwiseMin(v);
      bmax = bmax.cwiseMax(v);
    }
    const Eigen::Vector3f center = 0.5f * (bmin + bmax);
    cx = center.x();
    cy = center.y();
    cz = center.z();
  }
  geom2body.translation() = Eigen::Vector3f(-cx, -cy, -cz);

  auto body = std::make_shared<m3t::Body>(name, obj_path, unit_in_meter, true,
                                          true, geom2body);
  if (!body->SetUp()) {
    std::cerr << "Body SetUp failed\n";
    return 2;
  }

  const float diameter = body->maximum_body_diameter();
  if (sphere_radius <= 0.0f) {
    // Ensure sphere_radius comfortably exceeds M3T's minimum clip-space ratio (0.2).
    sphere_radius = std::max(0.8f, diameter * 2.0f);
  }

  if (out_region.has_parent_path()) {
    std::filesystem::create_directories(out_region.parent_path());
  }
  std::filesystem::remove(out_region);

  const auto t0 = std::chrono::steady_clock::now();
  auto region_model = std::make_shared<m3t::RegionModel>(
      name + "_region", body, out_region, sphere_radius, subdiv, n_points,
      max_rad_do, stride_do, false, image_size);
  if (!region_model->SetUp()) {
    std::cerr << "RegionModel generation failed\n";
    return 3;
  }
  const double region_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();

  std::cout << "region_ok path=" << out_region.string()
            << " bytes=" << std::filesystem::file_size(out_region)
            << " seconds=" << region_s << " diameter_m=" << diameter
            << " sphere_radius_m=" << sphere_radius
            << " center_m=(" << cx << "," << cy << "," << cz << ")"
            << " views=" << region_model->n_views() << "\n";

  if (!out_depth.empty()) {
    if (out_depth.has_parent_path()) {
      std::filesystem::create_directories(out_depth.parent_path());
    }
    std::filesystem::remove(out_depth);
    const auto td0 = std::chrono::steady_clock::now();
    auto depth_model = std::make_shared<m3t::DepthModel>(
        name + "_depth", body, out_depth, sphere_radius, subdiv, n_points,
        max_rad_do, stride_do, false, image_size);
    if (!depth_model->SetUp()) {
      std::cerr << "DepthModel generation failed\n";
      return 4;
    }
    const double depth_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - td0)
            .count();
    std::cout << "depth_ok path=" << out_depth.string()
              << " bytes=" << std::filesystem::file_size(out_depth)
              << " seconds=" << depth_s << "\n";
  }

  return 0;
}

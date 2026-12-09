// SPDX-License-Identifier: MIT
#pragma once

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

namespace cv {

template <typename Derived>
inline void cv2eigen(const Mat&, Eigen::MatrixBase<Derived>&) {}

template <typename Derived>
inline void eigen2cv(const Eigen::MatrixBase<Derived>&, Mat&) {}

}  // namespace cv

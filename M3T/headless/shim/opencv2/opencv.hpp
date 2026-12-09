// SPDX-License-Identifier: MIT
// Minimal image-view shim allowing headless region tracking without OpenCV.
#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using uchar = unsigned char;
using ushort = unsigned short;

#define CV_8U 0
#define CV_8UC1 0
#define CV_8UC3 16
#define CV_16U 2
#define CV_16UC1 2
#define CV_32F 5
#define CV_32FC1 5
#define CV_64F 6
#define CV_64FC1 6

namespace cv {

struct Exception : public std::runtime_error {
  Exception() : std::runtime_error("cv::Exception") {}
  explicit Exception(const std::string &m) : std::runtime_error(m) {}
};

template <typename T, int N>
struct Vec {
  T val[N]{};
  Vec() = default;
  Vec(T a, T b, T c) {
    val[0] = a;
    val[1] = b;
    val[2] = c;
  }
  Vec(T a, T b, T c, T d) {
    val[0] = a;
    val[1] = b;
    val[2] = c;
    val[3] = d;
  }
  T &operator[](int i) { return val[i]; }
  const T &operator[](int i) const { return val[i]; }
};

using Vec3b = Vec<uchar, 3>;
using Vec4b = Vec<uchar, 4>;

inline Vec3b operator*(const Vec3b &v, float s) {
  return Vec3b(uchar(v[0] * s), uchar(v[1] * s), uchar(v[2] * s));
}
inline Vec3b operator*(float s, const Vec3b &v) { return v * s; }
inline Vec3b operator+(const Vec3b &a, const Vec3b &b) {
  return Vec3b(uchar(a[0] + b[0]), uchar(a[1] + b[1]), uchar(a[2] + b[2]));
}

template <typename T>
struct Point_ {
  T x = 0;
  T y = 0;
  Point_() = default;
  Point_(T x_, T y_) : x(x_), y(y_) {}
  bool operator==(const Point_ &o) const { return x == o.x && y == o.y; }
  bool operator!=(const Point_ &o) const { return !(*this == o); }
};

using Point2i = Point_<int>;
using Point2f = Point_<float>;

template <typename T>
struct Point3_ {
  T x = 0;
  T y = 0;
  T z = 0;
  Point3_() = default;
  Point3_(T x_, T y_, T z_) : x(x_), y(y_), z(z_) {}
  template <typename U>
  Point3_(const Point3_<U> &o) : x(T(o.x)), y(T(o.y)), z(T(o.z)) {}
};

using Point3f = Point3_<float>;
using Point3d = Point3_<double>;

struct Size {
  int width = 0;
  int height = 0;
  Size() = default;
  Size(int w, int h) : width(w), height(h) {}
};

struct Scalar {
  double v[4]{0, 0, 0, 0};
  Scalar() = default;
  explicit Scalar(double a) { v[0] = a; }
  Scalar(double a, double b, double c, double d = 0) {
    v[0] = a;
    v[1] = b;
    v[2] = c;
    v[3] = d;
  }
};

enum RetrievalModes {
  RETR_EXTERNAL = 0,
  RETR_LIST = 1,
};

enum {
  FILLED = -1,
  COLOR_GRAY2BGR = 8,
  CHAIN_APPROX_NONE = 1,
};

inline int ElemSize(int type) {
  switch (type) {
    case CV_8UC1:
      return 1;
    case CV_8UC3:
      return 3;
    case CV_16UC1:
      return 2;
    case CV_32FC1:
      return 4;
    case CV_64FC1:
      return 8;
    default:
      return 1;
  }
}

class Mat {
 public:
  int rows = 0;
  int cols = 0;
  int type_ = CV_8UC1;
  size_t step_bytes = 0;
  uchar *data = nullptr;
  std::shared_ptr<std::vector<uchar>> owner;

  Mat() = default;
  Mat(int r, int c, int type) { create(r, c, type); }
  Mat(Size sz, int type) { create(sz.height, sz.width, type); }
  Mat(int r, int c, int type, void *ext_data, size_t step = 0)
      : rows(r),
        cols(c),
        type_(type),
        step_bytes(step ? step : size_t(c) * ElemSize(type)),
        data(static_cast<uchar *>(ext_data)) {}
  Mat(Size sz, int type, const Scalar &) { create(sz.height, sz.width, type); }
  Mat(int r, int c, int type, const Scalar &) { create(r, c, type); }

  void create(int r, int c, int type) {
    rows = r;
    cols = c;
    type_ = type;
    step_bytes = size_t(c) * ElemSize(type);
    owner = std::make_shared<std::vector<uchar>>(size_t(r) * step_bytes, 0);
    data = owner->empty() ? nullptr : owner->data();
  }
  bool empty() const { return data == nullptr || rows == 0 || cols == 0; }
  Size size() const { return {cols, rows}; }
  int type() const { return type_; }
  Mat clone() const {
    Mat m(rows, cols, type_);
    if (data && m.data) {
      for (int r = 0; r < rows; ++r) {
        std::memcpy(m.data + size_t(r) * m.step_bytes,
                    data + size_t(r) * step_bytes,
                    size_t(cols) * ElemSize(type_));
      }
    }
    return m;
  }
  void copyTo(Mat &dst) const { dst = clone(); }
  void convertTo(Mat &dst, int rtype, double = 1.0, double = 0.0) const {
    dst.create(rows, cols, rtype);
  }
  template <typename T>
  T &at(int r, int c) {
    return reinterpret_cast<T *>(data + size_t(r) * step_bytes)[c];
  }
  template <typename T>
  const T &at(int r, int c) const {
    return reinterpret_cast<const T *>(data + size_t(r) * step_bytes)[c];
  }
  template <typename T>
  T &at(Point2i pt) {
    return at<T>(pt.y, pt.x);
  }
  template <typename T>
  const T &at(Point2i pt) const {
    return at<T>(pt.y, pt.x);
  }
  template <typename T>
  T *ptr(int r = 0) {
    return reinterpret_cast<T *>(data + size_t(r) * step_bytes);
  }
  template <typename T>
  const T *ptr(int r = 0) const {
    return reinterpret_cast<const T *>(data + size_t(r) * step_bytes);
  }
};

template <typename T>
struct Mat_ : public Mat {
  Mat_() = default;
  Mat_(int r, int c) : Mat(r, c, CV_32FC1) {}
};
using Mat1f = Mat_<float>;

struct FileNodeIterator {
  int idx = 0;
  bool operator!=(const FileNodeIterator &o) const { return idx != o.idx; }
  FileNodeIterator &operator++() {
    ++idx;
    return *this;
  }
  struct Elem {
    double operator[](int) const { return 0.0; }
    Elem operator[](const char *) const { return {}; }
    Elem operator[](const std::string &) const { return {}; }
    operator int() const { return 0; }
    operator float() const { return 0.0f; }
    operator double() const { return 0.0; }
    operator std::string() const { return ""; }
    std::string string() const { return ""; }
  };
  Elem operator*() const { return {}; }
};

struct FileNode {
  enum { NONE = 0, SEQ = 5 };
  bool empty() const { return true; }
  int type() const { return NONE; }
  FileNode operator[](const std::string &) const { return {}; }
  FileNode operator[](const char *) const { return {}; }
  FileNodeIterator begin() const { return {0}; }
  FileNodeIterator end() const { return {0}; }
  template <typename T>
  void operator>>(T &) const {}
};

struct FileStorage {
  enum { READ = 0, WRITE = 1 };
  FileStorage() = default;
  FileStorage(const std::string &, int) {}
  bool open(const std::string &, int) { return false; }
  bool isOpened() const { return false; }
  void release() {}
  FileNode operator[](const std::string &) const { return {}; }
  FileNode operator[](const char *) const { return {}; }
  template <typename T>
  FileStorage &operator<<(const T &) {
    return *this;
  }
};

namespace samples {
inline std::string findFile(const std::string &p) { return p; }
}  // namespace samples

inline void imshow(const std::string &, const Mat &) {}
inline bool imwrite(const std::string &, const Mat &) { return false; }
inline int waitKey(int = 0) { return -1; }
inline void cvtColor(const Mat &, Mat &, int) {}
inline void circle(Mat &, Point2i, int, const Vec3b &, int = 1) {}
inline void line(Mat &, Point2i, Point2i, const Vec3b &, int = 1) {}
inline void LUT(const Mat &, const Mat &, Mat &) {}
inline int countNonZero(const Mat &) { return 0; }
inline void findContours(const Mat &, std::vector<std::vector<Point2i>> &, int,
                         int) {}
inline Mat operator-(const Mat &a, double) { return a; }
inline Mat operator*(const Mat &a, double) { return a; }

}  // namespace cv

// Scany – gemeinsame Grundtypen. Alle Längen in Millimetern, rechtshändiges Koordinatensystem.
#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace scany {

using Vec2f = Eigen::Vector2f;
using Vec3f = Eigen::Vector3f;
using Vec3d = Eigen::Vector3d;
using Vec3i = Eigen::Vector3i;
using Mat3f = Eigen::Matrix3f;
using Mat3d = Eigen::Matrix3d;
using Pose = Eigen::Isometry3f;   // Starrkörper-Transformation (Modell <- Kamera, sofern nicht anders gesagt)
using PoseD = Eigen::Isometry3d;
using Rgba = std::array<uint8_t, 4>;

/// Dicht gespeichertes Bild. T = uint8_t / uint16_t / float; ch Kanäle, zeilenweise, ohne Padding.
template <class T>
struct Image {
  int w = 0, h = 0, ch = 1;
  std::vector<T> px;
  Image() = default;
  Image(int w_, int h_, int ch_ = 1, T v = T()) : w(w_), h(h_), ch(ch_), px((size_t)w_ * h_ * ch_, v) {}
  bool empty() const { return px.empty(); }
  T* row(int y) { return px.data() + (size_t)y * w * ch; }
  const T* row(int y) const { return px.data() + (size_t)y * w * ch; }
  T& at(int x, int y, int c = 0) { return px[((size_t)y * w + x) * ch + c]; }
  const T& at(int x, int y, int c = 0) const { return px[((size_t)y * w + x) * ch + c]; }
};
using ImageU8 = Image<uint8_t>;
using ImageU16 = Image<uint16_t>;
using ImageF = Image<float>;

/// Dreiecksnetz. N, C sind leer oder pro Eckpunkt; UV leer oder pro Dreiecksecke (3*F.size()).
/// tag ist leer oder pro Dreieck (z. B. Kennung der erkannten Geometrie, -1 = keine).
struct Mesh {
  std::vector<Vec3f> V;
  std::vector<Vec3f> N;
  std::vector<Rgba> C;
  std::vector<Vec3i> F;
  std::vector<Vec2f> UV;             // Ursprung unten links (OBJ-Konvention)
  std::shared_ptr<ImageU8> texture;  // RGB, 3 Kanäle
  std::vector<int> tag;
  bool empty() const { return F.empty() || V.empty(); }
};

/// Punktwolke. N, C, conf leer oder pro Punkt.
struct PointCloud {
  std::vector<Vec3f> P;
  std::vector<Vec3f> N;
  std::vector<Rgba> C;
  std::vector<float> conf;
  size_t size() const { return P.size(); }
  bool empty() const { return P.empty(); }
};

struct BBox {
  Vec3f lo = Vec3f::Constant(1e30f), hi = Vec3f::Constant(-1e30f);
  void add(const Vec3f& p) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
  bool valid() const { return lo.x() <= hi.x(); }
  Vec3f size() const { return valid() ? Vec3f(hi - lo) : Vec3f(Vec3f::Zero()); }
  Vec3f center() const { return valid() ? Vec3f(0.5f * (lo + hi)) : Vec3f(Vec3f::Zero()); }
  float diag() const { return size().norm(); }
};
inline BBox bboxOf(const std::vector<Vec3f>& P) { BBox b; for (auto& p : P) b.add(p); return b; }

/// Fortschritt + Abbruch. Rückgabe false = Benutzer hat abgebrochen. Darf leer sein.
using Progress = std::function<bool(float fraction, const char* stage)>;
struct Cancelled : std::exception { const char* what() const noexcept override { return "abgebrochen"; } };
inline void report(const Progress& p, float f, const char* stage) { if (p && !p(f, stage)) throw Cancelled(); }

struct Error : std::runtime_error { using std::runtime_error::runtime_error; };

}  // namespace scany

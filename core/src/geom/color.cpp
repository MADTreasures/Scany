// Farbkorrektur und Übernahme der Textur in Eckpunktfarben.
#include <algorithm>
#include <cmath>

#include "base/parallel.h"
#include "geom/texture.h"

namespace scany {
namespace {
struct Lut {
  float t[3][256];
  float sat;
  explicit Lut(const ColorAdjust& a) : sat(std::max(0.f, a.saturation)) {
    const float temp = std::clamp(a.temperature, -1.f, 1.f);
    const float gain[3] = {1 + 0.25f * temp, 1 + 0.03f * temp, 1 - 0.25f * temp};  // wärmer = mehr Rot, weniger Blau
    const float ig = 1.f / std::clamp(a.gamma, 0.1f, 10.f);
    for (int c = 0; c < 3; c++)
      for (int i = 0; i < 256; i++) {
        float v = i / 255.f * gain[c] + 0.5f * std::clamp(a.brightness, -1.f, 1.f);
        v = (v - 0.5f) * std::max(0.f, a.contrast) + 0.5f;
        t[c][i] = std::pow(std::clamp(v, 0.f, 1.f), ig) * 255.f;
      }
  }
  void apply(uint8_t* p) const {
    const float r = t[0][p[0]], g = t[1][p[1]], b = t[2][p[2]];
    const float y = 0.299f * r + 0.587f * g + 0.114f * b;
    p[0] = (uint8_t)std::clamp(y + (r - y) * sat + 0.5f, 0.f, 255.f);
    p[1] = (uint8_t)std::clamp(y + (g - y) * sat + 0.5f, 0.f, 255.f);
    p[2] = (uint8_t)std::clamp(y + (b - y) * sat + 0.5f, 0.f, 255.f);
  }
};
}  // namespace

void adjustColors(Mesh& m, const ColorAdjust& a) {
  const Lut l(a);
  parallelFor(m.C.size(), 8192, [&](size_t i) { l.apply(m.C[i].data()); });
  if (m.texture && !m.texture->empty()) {
    auto t = std::make_shared<ImageU8>(*m.texture);  // Kopie: andere Netze (Rückgängig) teilen sich das Bild
    if (t->ch >= 3) parallelFor(t->h, 16, [&](size_t y) {
      uint8_t* p = t->row((int)y);
      for (int x = 0; x < t->w; x++, p += t->ch) l.apply(p);
    });
    m.texture = t;
  }
}

void adjustColors(PointCloud& c, const ColorAdjust& a) {
  const Lut l(a);
  parallelFor(c.C.size(), 8192, [&](size_t i) { l.apply(c.C[i].data()); });
}

void textureToVertexColors(Mesh& m) {
  if (!m.texture || m.texture->empty() || m.UV.size() != 3 * m.F.size()) throw Error("Das Netz hat keine Textur.");
  const ImageU8& t = *m.texture;
  const int ch = t.ch;
  auto sample = [&](const Vec2f& uv, float* out) {
    const float x = std::clamp(uv.x() * t.w - 0.5f, 0.f, t.w - 1.f), y = std::clamp((1 - uv.y()) * t.h - 0.5f, 0.f, t.h - 1.f);
    const int x0 = (int)x, y0 = (int)y, x1 = std::min(x0 + 1, t.w - 1), y1 = std::min(y0 + 1, t.h - 1);
    const float fx = x - x0, fy = y - y0;
    for (int k = 0; k < 3; k++) {
      const int c = ch >= 3 ? k : 0;
      out[k] = (t.at(x0, y0, c) * (1 - fx) + t.at(x1, y0, c) * fx) * (1 - fy) + (t.at(x0, y1, c) * (1 - fx) + t.at(x1, y1, c) * fx) * fy;
    }
  };
  struct A { float c[3] = {0, 0, 0}, w = 0; };
  std::vector<A> acc(m.V.size());
  for (size_t f = 0; f < m.F.size(); f++) {
    const Vec3i& F = m.F[f];
    const float area = (m.V[F[1]] - m.V[F[0]]).cross(m.V[F[2]] - m.V[F[0]]).norm() + 1e-12f;
    const Vec2f ctr = (m.UV[3 * f] + m.UV[3 * f + 1] + m.UV[3 * f + 2]) / 3.f;
    for (int k = 0; k < 3; k++) {
      float c[3], d[3];
      // Ecke und leicht nach innen versetzt abtasten: weniger Rauschen und kein Einfluss des Kartenrandes
      sample(m.UV[3 * f + k], c);
      sample(m.UV[3 * f + k] * 0.8f + ctr * 0.2f, d);
      A& a = acc[F[k]];
      for (int q = 0; q < 3; q++) a.c[q] += area * 0.5f * (c[q] + d[q]);
      a.w += area;
    }
  }
  const bool had = m.C.size() == m.V.size();
  if (!had) m.C.assign(m.V.size(), Rgba{200, 200, 200, 255});
  for (size_t i = 0; i < m.V.size(); i++)
    if (acc[i].w > 0) for (int k = 0; k < 3; k++) m.C[i][k] = (uint8_t)std::clamp(acc[i].c[k] / acc[i].w + 0.5f, 0.f, 255.f);
}
}  // namespace scany

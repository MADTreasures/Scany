#include "sensor/markers.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <numeric>

namespace scany {
std::vector<Marker2D> detectMarkers(const ImageU8& g, float rMin, float rMax, size_t maxCount) {
  std::vector<Marker2D> out;
  const int w = g.w, h = g.h;
  if (w < 32 || h < 32) return out;
  // Integralbild für die örtliche Schwelle
  static thread_local std::vector<uint32_t> I;
  I.assign((size_t)(w + 1) * (h + 1), 0);
  for (int y = 0; y < h; y++) { uint32_t s = 0; const uint8_t* r = g.row(y); for (int x = 0; x < w; x++) { s += r[x]; I[(size_t)(y + 1) * (w + 1) + x + 1] = I[(size_t)y * (w + 1) + x + 1] + s; } }
  auto mean = [&](int x0, int y0, int x1, int y1) {
    x0 = std::max(0, x0); y0 = std::max(0, y0); x1 = std::min(w, x1); y1 = std::min(h, y1);
    return (float)(I[(size_t)y1 * (w + 1) + x1] - I[(size_t)y0 * (w + 1) + x1] - I[(size_t)y1 * (w + 1) + x0] + I[(size_t)y0 * (w + 1) + x0]) / ((x1 - x0) * (y1 - y0));
  };
  const int R = std::max(6, (int)(rMax * 0.8f));
  static thread_local std::vector<uint8_t> bin;
  bin.assign((size_t)w * h, 0);
  for (int y = 1; y < h - 1; y++) for (int x = 1; x < w - 1; x++) { int v = g.at(x, y); if (v > 60 && v > mean(x - R, y - R, x + R + 1, y + R + 1) * 1.15f + 12) bin[(size_t)y * w + x] = 1; }
  std::vector<int> st;
  std::vector<std::pair<int, int>> px;
  const float aMin = 3.1416f * rMin * rMin * 0.5f, aMax = 3.1416f * rMax * rMax;
  for (int y0 = 1; y0 < h - 1; y0++) for (int x0 = 1; x0 < w - 1; x0++) {
    if (bin[(size_t)y0 * w + x0] != 1) continue;
    px.clear(); st.assign(1, y0 * w + x0);
    bin[(size_t)y0 * w + x0] = 2;
    bool big = false;
    while (!st.empty()) {
      int i = st.back(); st.pop_back();
      int x = i % w, y = i / w;
      if (px.size() < (size_t)aMax + 1) px.push_back({x, y}); else big = true;
      for (int d : {-1, 1, -w, w}) if (bin[i + d] == 1) { bin[i + d] = 2; st.push_back(i + d); }
    }
    if (big || px.size() < aMin) continue;
    // helligkeitsgewichtete Momente
    double sw = 0, mx = 0, my = 0;
    for (auto& p : px) { double v = g.at(p.first, p.second); sw += v; mx += v * p.first; my += v * p.second; }
    mx /= sw; my /= sw;
    double cxx = 0, cyy = 0, cxy = 0, n = (double)px.size(), ux = 0, uy = 0;
    for (auto& p : px) { ux += p.first; uy += p.second; }
    ux /= n; uy /= n;
    for (auto& p : px) { double a = p.first - ux, b = p.second - uy; cxx += a * a; cyy += b * b; cxy += a * b; }
    cxx /= n; cyy /= n; cxy /= n;
    double tr = cxx + cyy, det = cxx * cyy - cxy * cxy, dq = std::sqrt(std::max(0., tr * tr / 4 - det)), l1 = tr / 2 + dq, l2 = tr / 2 - dq;
    if (l2 <= 0) continue;
    double a = 2 * std::sqrt(l1), b = 2 * std::sqrt(l2);          // Halbachsen der Ellipse
    if (a / b > 2.6 || a > rMax || b < rMin * 0.6) continue;
    double fill = n / (M_PI * a * b);                             // 1 = volle Ellipse
    if (fill < 0.88 || fill > 1.1) continue;
    // Ring ausserhalb muss rundum deutlich dunkler sein
    double th = 0.5 * std::atan2(2 * cxy, cxx - cyy), c = std::cos(th), s = std::sin(th);
    double in = sw / n; int dark = 0; double ringSum = 0;
    bool edge = false;
    for (int k = 0; k < 24; k++) {
      double t = k * M_PI / 12, e = 1.35 * a * std::cos(t), f = 1.35 * b * std::sin(t);
      int x = (int)std::lround(ux + c * e - s * f), y = (int)std::lround(uy + s * e + c * f);
      if (x < 0 || y < 0 || x >= w || y >= h) { edge = true; break; }
      double v = g.at(x, y);
      ringSum += v;
      if (v < 0.62 * in) dark++;
    }
    if (edge || dark < 22) continue;
    out.push_back({(float)mx, (float)my, (float)std::sqrt(a * b), (float)(in - ringSum / 24)});
  }
  std::sort(out.begin(), out.end(), [](auto& p, auto& q) { return p.quality > q.quality; });
  if (out.size() > maxCount) out.resize(maxCount);
  return out;
}

std::vector<Vec3f> locateMarkers(const std::vector<Marker2D>& M, const ImageF& z, const RigModel& cam, const Image<Vec2f>& uv) {
  std::vector<Vec3f> out;
  const float cf = cam.cfx;
  for (auto& m : M) {
    float r0 = m.r * 1.0f, r1 = std::max(m.r * 3.2f, m.r + 5);
    std::vector<Vec3f> p;
    for (int y = 0; y < uv.h; y++) for (int x = 0; x < uv.w; x++) {
      const Vec2f& q = uv.at(x, y);
      float du = q.x() - m.u, dv = q.y() - m.v;
      if (std::fabs(du) > r1 || std::fabs(dv) > r1) continue;
      float d = du * du + dv * dv;
      if (d < r0 * r0 || d > r1 * r1 || z.at(x, y) <= 0) continue;
      p.push_back(cam.backproject(x, y, z.at(x, y)));
    }
    if (p.size() < 12) continue;
    // Ebene robust: Median des Abstands, dann Ausgleich
    Vec3f c, n;
    std::vector<uint8_t> use(p.size(), 1);
    float rms = 1e9f;
    for (int it = 0; it < 3; it++) {
      c.setZero(); int k = 0;
      for (size_t i = 0; i < p.size(); i++) if (use[i]) { c += p[i]; k++; }
      if (k < 10) break;
      c /= (float)k;
      Mat3f C = Mat3f::Zero();
      for (size_t i = 0; i < p.size(); i++) if (use[i]) C += (p[i] - c) * (p[i] - c).transpose();
      Eigen::SelfAdjointEigenSolver<Mat3f> es(C);
      n = es.eigenvectors().col(0);
      rms = std::sqrt(std::max(0.f, es.eigenvalues()[0]) / k);
      for (size_t i = 0; i < p.size(); i++) use[i] = std::fabs(n.dot(p[i] - c)) < std::max(0.15f, 2.5f * rms);
    }
    if (rms > 1.0f) continue;
    // Strahl der Farbkamera (Verzeichnung iterativ umkehren)
    float xd = (m.u - cam.ccx) / cf, yd = (m.v - cam.ccy) / cam.cfy, x = xd, y = yd;
    for (int i = 0; i < 8; i++) {
      float r2 = x * x + y * y, rad = (1 + r2 * (cam.cd[0] + r2 * (cam.cd[1] + r2 * cam.cd[2]))) / (1 + r2 * (cam.cd[3] + r2 * (cam.cd[4] + r2 * cam.cd[5])));
      x = (xd - 2 * cam.cd[6] * x * y - cam.cd[7] * (r2 + 2 * x * x)) / rad;
      y = (yd - cam.cd[6] * (r2 + 2 * y * y) - 2 * cam.cd[7] * x * y) / rad;
    }
    Vec3f d = cam.R.transpose() * Vec3f(x, y, 1), o = -(cam.R.transpose() * cam.T);
    float den = n.dot(d);
    if (std::fabs(den) < 0.2f * d.norm()) continue;
    float t = n.dot(c - o) / den;
    if (t <= 0) continue;
    out.push_back(o + d * t);
  }
  return out;
}

int MarkerMap::match(const Vec3f& w, float tol) const {
  int b = -1; float bd = tol * tol;
  for (size_t i = 0; i < m.size(); i++) { float d = (m[i].p - w).squaredNorm(); if (d < bd) { bd = d; b = (int)i; } }
  return b;
}
void MarkerMap::update(const std::vector<Vec3f>& cam, const Pose& T, float tol) {
  for (auto& c : cam) {
    Vec3f w = T * c;
    int i = match(w, tol);
    if (i >= 0) { auto& e = m[i]; int n = std::min(e.n, 200); e.p = (e.p * n + w) / (n + 1.f); e.n++; }
    else if (match(w, tol * 2.5f) < 0) m.push_back({w, 1});
  }
}
}  // namespace scany

// Messfunktionen: Kreis, Zylinder/Kugel an einer Stelle, Wandstärke, Winkel, Weg über die Oberfläche, Schnittkontur.
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <queue>
#include <unordered_map>

#include "base/parallel.h"
#include "cad/tools.h"
#include "geom/mesh_ops.h"

namespace scany {
namespace {
constexpr float kPi = 3.14159265358979f;

struct Topo {  // Eckpunkt -> angrenzende Dreiecke
  std::vector<uint32_t> s, f;
  explicit Topo(const Mesh& m) : s(m.V.size() + 1, 0), f(3 * m.F.size()) {
    for (auto& t : m.F) for (int k = 0; k < 3; k++) s[t[k] + 1]++;
    for (size_t i = 0; i < m.V.size(); i++) s[i + 1] += s[i];
    std::vector<uint32_t> p(s.begin(), s.end() - 1);
    for (size_t i = 0; i < m.F.size(); i++) for (int k = 0; k < 3; k++) f[p[m.F[i][k]]++] = (uint32_t)i;
  }
};

Vec3f rawNormal(const Mesh& m, int f) {  // Länge = doppelte Fläche
  const Vec3i& t = m.F[f];
  return (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]);
}
bool validFace(const Mesh& m, int f) { return f >= 0 && f < (int)m.F.size(); }

float localEdge(const Mesh& m, int f) {
  const Vec3i& t = m.F[f];
  return ((m.V[t[0]] - m.V[t[1]]).norm() + (m.V[t[1]] - m.V[t[2]]).norm() + (m.V[t[2]] - m.V[t[0]]).norm()) / 3;
}

float pointTriDist2(const Vec3f& p, const Vec3f& a, const Vec3f& b, const Vec3f& c) {
  const Vec3f ab = b - a, ac = c - a, ap = p - a;
  const float d1 = ab.dot(ap), d2 = ac.dot(ap);
  if (d1 <= 0 && d2 <= 0) return ap.squaredNorm();
  const Vec3f bp = p - b;
  const float d3 = ab.dot(bp), d4 = ac.dot(bp);
  if (d3 >= 0 && d4 <= d3) return bp.squaredNorm();
  const float vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return (ap - ab * (d1 / std::max(d1 - d3, 1e-30f))).squaredNorm();
  const Vec3f cp = p - c;
  const float d5 = ab.dot(cp), d6 = ac.dot(cp);
  if (d6 >= 0 && d5 <= d6) return cp.squaredNorm();
  const float vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return (ap - ac * (d2 / std::max(d2 - d6, 1e-30f))).squaredNorm();
  const float va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return (bp - (c - b) * ((d4 - d3) / std::max((d4 - d3) + (d5 - d6), 1e-30f))).squaredNorm();
  const Vec3f n = ab.cross(ac);
  const float l2 = n.squaredNorm();
  if (!(l2 > 0)) return ap.squaredNorm();
  const float d = n.dot(ap);
  return d * d / l2;
}

// Zusammenhängende Dreiecke um f im Umkreis r (euklidisch); harte Knicke (> maxBend Grad) begrenzen
std::vector<int> growRegion(const Mesh& m, const Topo& t, int f0, const Vec3f& p, float r, float maxBendDeg, size_t maxFaces = 60000) {
  std::unordered_map<int, uint8_t> seen;
  std::vector<int> out{f0};
  seen[f0] = 1;
  const float cb = std::cos(maxBendDeg * kPi / 180), r2 = r * r;
  for (size_t h = 0; h < out.size() && out.size() < maxFaces; h++) {
    const Vec3i& F = m.F[out[h]];
    const Vec3f n0 = rawNormal(m, out[h]).normalized();
    for (int k = 0; k < 3; k++) {
      const int a = F[k], b = F[(k + 1) % 3];
      for (uint32_t q = t.s[a]; q < t.s[a + 1]; q++) {
        const int g = (int)t.f[q];
        const Vec3i& G = m.F[g];
        if (g == out[h] || (G[0] != b && G[1] != b && G[2] != b) || seen.count(g)) continue;
        if (pointTriDist2(p, m.V[G[0]], m.V[G[1]], m.V[G[2]]) > r2) continue;
        const Vec3f n1 = rawNormal(m, g);
        const float l = n1.norm();
        if (l > 0 && n0.dot(n1) < cb * l) continue;
        seen[g] = 1;
        out.push_back(g);
      }
    }
  }
  return out;
}

struct Samples { std::vector<Vec3d> p, n; };
// Eckpunkte der Region mit flächengewichteten Normalen (nur aus der Region -> scharfe Kanten verfälschen nichts)
Samples regionSamples(const Mesh& m, const std::vector<int>& reg) {
  std::unordered_map<int, int> id;
  Samples s;
  for (int f : reg) {
    const Vec3d n = rawNormal(m, f).cast<double>();
    for (int k = 0; k < 3; k++) {
      auto [it, fresh] = id.try_emplace(m.F[f][k], (int)s.p.size());
      if (fresh) { s.p.push_back(m.V[m.F[f][k]].cast<double>()); s.n.push_back(Vec3d::Zero()); }
      s.n[it->second] += n;
    }
  }
  for (auto& n : s.n) if (n.norm() > 0) n.normalize();
  return s;
}

struct Cyl { Vec3d c = Vec3d::Zero(), a = Vec3d::UnitZ(); double r = 0, rms = 1e30; bool ok = false; };
struct Sph { Vec3d c = Vec3d::Zero(); double r = 0, rms = 1e30; bool ok = false; };

// Zylinder: Achse aus den Normalen, danach Gauß-Newton über alle Parameter
Cyl fitCyl(const Samples& s, const Cyl* init) {
  Cyl z;
  const size_t n = s.p.size();
  if (n < 8) return z;
  Vec3d ctr = Vec3d::Zero();
  for (auto& p : s.p) ctr += p;
  ctr /= n;
  if (init) z = *init;
  else {
    Mat3d N = Mat3d::Zero();
    for (auto& v : s.n) N += v * v.transpose();
    Eigen::SelfAdjointEigenSolver<Mat3d> es(N / n);
    z.a = es.eigenvectors().col(0);
    if (es.eigenvalues()[1] < 1e-4) return z;  // praktisch eben
    // Kreis in der Ebene senkrecht zur Achse: (Kasa) + Normalen
    const Vec3d u = z.a.unitOrthogonal(), v = z.a.cross(u);
    Mat3d A = Mat3d::Zero();
    Vec3d b = Vec3d::Zero();
    for (auto& p : s.p) {
      const Vec3d d = p - ctr;
      const Vec3d row(d.dot(u), d.dot(v), 1);
      const double q = row.x() * row.x() + row.y() * row.y();
      A += row * row.transpose();
      b += q * row;
    }
    const Vec3d x = A.ldlt().solve(b);
    const double r2 = x.z() + 0.25 * (x.x() * x.x() + x.y() * x.y());
    if (!x.allFinite() || !(r2 > 0)) return z;
    z.c = ctr + 0.5 * x.x() * u + 0.5 * x.y() * v;
    z.r = std::sqrt(r2);
  }
  for (int it = 0; it < 15; it++) {
    const Vec3d u = z.a.unitOrthogonal(), v = z.a.cross(u);
    z.c += z.a * z.a.dot(ctr - z.c);
    Eigen::Matrix<double, 5, 5> H = Eigen::Matrix<double, 5, 5>::Zero();
    Eigen::Matrix<double, 5, 1> g = Eigen::Matrix<double, 5, 1>::Zero();
    double e2 = 0;
    for (auto& p : s.p) {
      const Vec3d d = p - z.c;
      const double h = d.dot(z.a);
      const Vec3d q = d - h * z.a;
      const double l = q.norm();
      if (l < 1e-12) continue;
      const Vec3d e = q / l;
      const double r = l - z.r;
      Eigen::Matrix<double, 5, 1> J;
      J << -e.dot(u), -e.dot(v), -h * e.dot(u), -h * e.dot(v), -1;
      H += J * J.transpose();
      g += J * r;
      e2 += r * r;
    }
    z.rms = std::sqrt(e2 / n);
    H.diagonal() *= 1 + 1e-9;
    const Eigen::Matrix<double, 5, 1> x = -H.ldlt().solve(g);
    if (!x.allFinite()) return Cyl();
    z.c += x[0] * u + x[1] * v;
    z.a = (z.a + x[2] * u + x[3] * v).normalized();
    z.r += x[4];
    if (!(z.r > 0) || !std::isfinite(z.r)) return Cyl();
    if (x.norm() < 1e-9 * (1 + z.r)) break;
  }
  z.ok = true;
  return z;
}
Sph fitSph(const Samples& s) {
  Sph z;
  const size_t n = s.p.size();
  if (n < 8) return z;
  Vec3d ctr = Vec3d::Zero();
  for (auto& p : s.p) ctr += p;
  ctr /= n;
  Eigen::Matrix4d A = Eigen::Matrix4d::Zero();
  Eigen::Vector4d b = Eigen::Vector4d::Zero();
  for (auto& p : s.p) {
    const Vec3d d = p - ctr;
    const Eigen::Vector4d row(d.x(), d.y(), d.z(), 1);
    A += row * row.transpose();
    b += d.squaredNorm() * row;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(A, Eigen::EigenvaluesOnly);
  if (!(es.eigenvalues()[0] > 0)) return z;
  const Eigen::Vector4d x = A.ldlt().solve(b);
  const double r2 = x[3] + 0.25 * x.head<3>().squaredNorm();
  if (!x.allFinite() || !(r2 > 0)) return z;
  z.c = ctr + 0.5 * x.head<3>();
  z.r = std::sqrt(r2);
  for (int it = 0; it < 15; it++) {
    Eigen::Matrix4d H = Eigen::Matrix4d::Zero();
    Eigen::Vector4d g = Eigen::Vector4d::Zero();
    double e2 = 0;
    for (auto& p : s.p) {
      const Vec3d d = p - z.c;
      const double l = d.norm();
      if (l < 1e-12) continue;
      Eigen::Vector4d J;
      J << -d / l, -1;
      H += J * J.transpose();
      g += J * (l - z.r);
      e2 += (l - z.r) * (l - z.r);
    }
    z.rms = std::sqrt(e2 / n);
    const Eigen::Vector4d dx = -H.ldlt().solve(g);
    if (!dx.allFinite()) return Sph();
    z.c += dx.head<3>();
    z.r += dx[3];
    if (!(z.r > 0)) return Sph();
    if (dx.norm() < 1e-9 * (1 + z.r)) break;
  }
  z.ok = true;
  return z;
}
}  // namespace

CircleFit fitCircle3d(const std::vector<Vec3f>& pts) {
  CircleFit f;
  const size_t n = pts.size();
  if (n < 3) return f;
  Vec3d c = Vec3d::Zero();
  for (auto& p : pts) { if (!p.allFinite()) return f; c += p.cast<double>(); }
  c /= n;
  Mat3d C = Mat3d::Zero();
  for (auto& p : pts) { const Vec3d d = p.cast<double>() - c; C += d * d.transpose(); }
  Eigen::SelfAdjointEigenSolver<Mat3d> es(C / n);
  const double ext = es.eigenvalues()[2];
  if (!(ext > 0) || !(es.eigenvalues()[1] > 1e-7 * ext)) return f;  // kollinear
  const Vec3d nn = es.eigenvectors().col(0), u = es.eigenvectors().col(2), v = nn.cross(u);
  Mat3d A = Mat3d::Zero();
  Vec3d b = Vec3d::Zero();
  std::vector<Eigen::Vector2d> q(n);
  double plane2 = 0;
  for (size_t i = 0; i < n; i++) {
    const Vec3d d = pts[i].cast<double>() - c;
    q[i] = {d.dot(u), d.dot(v)};
    plane2 += std::pow(d.dot(nn), 2);
    const Vec3d row(q[i].x(), q[i].y(), 1);
    A += row * row.transpose();
    b += q[i].squaredNorm() * row;
  }
  const Vec3d x = A.ldlt().solve(b);
  double cx = 0.5 * x.x(), cy = 0.5 * x.y(), r2 = x.z() + cx * cx + cy * cy;
  if (!x.allFinite() || !(r2 > 0)) return f;
  double r = std::sqrt(r2), e2 = 0;
  for (int it = 0; it < 30; it++) {  // geometrischer Abstand (Gauß-Newton)
    Mat3d H = Mat3d::Zero();
    Vec3d g = Vec3d::Zero();
    e2 = 0;
    for (auto& p : q) {
      const double dx = p.x() - cx, dy = p.y() - cy, l = std::hypot(dx, dy);
      if (l < 1e-12) continue;
      const Vec3d J(-dx / l, -dy / l, -1);
      const double e = l - r;
      H += J * J.transpose();
      g += J * e;
      e2 += e * e;
    }
    H.diagonal() *= 1 + 1e-10;
    const Vec3d s = -H.ldlt().solve(g);
    if (!s.allFinite()) break;
    cx += s.x(); cy += s.y(); r += s.z();
    if (s.norm() < 1e-10 * (1 + r)) break;
  }
  if (!(r > 0) || !std::isfinite(r)) return f;
  f.c = (c + cx * u + cy * v).cast<float>();
  f.n = nn.cast<float>().normalized();
  f.r = (float)r;
  f.rms = (float)std::sqrt((e2 + plane2) / n);
  f.ok = r < 1e4 * std::sqrt(ext);  // nahezu gerade -> kein Kreis
  return f;
}

RoundMeasure measureRoundAt(const Mesh& m, int face, const Vec3f& p) {
  RoundMeasure best;
  if (!validFace(m, face)) return best;
  const Topo t(m);
  const float diag = bboxOf(m.V).diag();
  float e = localEdge(m, face);
  {  // mittlere Kantenlänge im Umfeld (einzelne lange Dreiecke täuschen)
    const auto reg = growRegion(m, t, face, p, 3 * e, 50, 400);
    double s = 0;
    for (int f : reg) s += localEdge(m, f);
    e = std::max((float)(s / reg.size()), 1e-5f * diag);
  }
  double bestScore = 0;
  for (float R = 3 * e; R < 0.8f * diag; R *= 1.6f) {
    const std::vector<int> reg = growRegion(m, t, face, p, R, 50);
    if (reg.size() < 8) continue;
    const Samples s = regionSamples(m, reg);
    if (s.p.size() < 8) continue;
    // Ebene als Vergleich
    Vec3d c = Vec3d::Zero();
    for (auto& q : s.p) c += q;
    c /= s.p.size();
    Mat3d C = Mat3d::Zero();
    for (auto& q : s.p) C += (q - c) * (q - c).transpose();
    Eigen::SelfAdjointEigenSolver<Mat3d> es(C / s.p.size());
    const double flat = std::sqrt(std::max(0.0, es.eigenvalues()[0])), ext = std::sqrt(std::max(1e-30, es.eigenvalues()[2]));
    if (flat < 0.004 * ext) continue;  // eben
    const Cyl z = fitCyl(s, nullptr);
    const Sph k = fitSph(s);
    // Normalen müssen zum Modell passen (Welligkeit/Kanten ausschließen)
    auto normalFit = [&](const std::function<Vec3d(const Vec3d&)>& nr) {
      double a = 0;
      for (size_t i = 0; i < s.p.size(); i++) a += std::fabs(nr(s.p[i]).dot(s.n[i]));
      return a / s.p.size();
    };
    int kind = 0;
    double rms = 1e30, r = 0, nf = 0;
    if (z.ok && z.r < 3 * diag) {
      nf = normalFit([&](const Vec3d& q) { const Vec3d d = q - z.c; return Vec3d((d - d.dot(z.a) * z.a).normalized()); });
      if (nf > 0.95) { kind = 1; rms = z.rms; r = z.r; }
    }
    if (k.ok && k.r < 3 * diag && k.rms < 0.7 * rms) {
      const double nk = normalFit([&](const Vec3d& q) { return Vec3d((q - k.c).normalized()); });
      if (nk > 0.95) { kind = 2; rms = k.rms; r = k.r; }
    }
    if (!kind) continue;
    // Abdeckung (Winkelbereich) und relative Genauigkeit
    const double cover = std::min(1.0, ext / r);
    const double rel = rms / std::min(r, 3 * flat + 1e-12);
    if (rel > 0.2) { if (bestScore > 0) break; continue; }
    const double score = cover * std::sqrt((double)std::min<size_t>(s.p.size(), 400) / 400.0) * (1 - 4 * rel);
    if (score <= bestScore) continue;
    bestScore = score;
    best.kind = kind;
    best.radius = (float)r;
    best.rms = (float)rms;
    best.c = (kind == 1 ? Vec3d(z.c) : k.c).cast<float>();
    best.axis = kind == 1 ? Vec3f(z.a.cast<float>()) : Vec3f(0, 0, 1);
  }
  if (!best.kind) return best;
  // Verfeinern: alle angrenzenden Dreiecke hinzunehmen, die auf der gefundenen Fläche liegen
  for (int it = 0; it < 3; it++) {
    const double tol = std::max({3.0 * best.rms, 0.002 * best.radius, 1e-6 * diag});
    std::vector<int> reg{face};
    std::unordered_map<int, uint8_t> seen{{face, 1}};
    auto fits = [&](int f) {
      Vec3f c = Vec3f::Zero();
      for (int k = 0; k < 3; k++) {
        Vec3f d = m.V[m.F[f][k]] - best.c;
        if (best.kind == 1) d -= d.dot(best.axis) * best.axis;
        if (std::fabs(d.norm() - best.radius) > tol) return false;
        c += d;
      }
      return std::fabs(rawNormal(m, f).normalized().dot(c.normalized())) > 0.85f;
    };
    for (size_t h = 0; h < reg.size() && reg.size() < 200000; h++)
      for (int k = 0; k < 3; k++) {
        const int a = m.F[reg[h]][k];
        for (uint32_t q = t.s[a]; q < t.s[a + 1]; q++) {
          const int g = (int)t.f[q];
          if (seen.count(g)) continue;
          seen[g] = 1;
          if (fits(g)) reg.push_back(g);
        }
      }
    if (reg.size() < 8) break;
    const Samples s = regionSamples(m, reg);
    if (best.kind == 1) {
      Cyl i;
      i.c = best.c.cast<double>(); i.a = best.axis.cast<double>(); i.r = best.radius;
      const Cyl z = fitCyl(s, &i);
      if (!z.ok || std::fabs(z.r - best.radius) > 0.3 * best.radius) break;
      best.c = z.c.cast<float>(); best.axis = z.a.cast<float>().normalized(); best.radius = (float)z.r; best.rms = (float)z.rms;
    } else {
      const Sph z = fitSph(s);
      if (!z.ok || std::fabs(z.r - best.radius) > 0.3 * best.radius) break;
      best.c = z.c.cast<float>(); best.radius = (float)z.r; best.rms = (float)z.rms;
    }
  }
  Vec3f d = p - best.c;
  if (best.kind == 1) {
    best.c += best.axis * best.axis.dot(p - best.c);  // Mitte auf Höhe der angetippten Stelle
    d = p - best.c;
  }
  best.concave = rawNormal(m, face).dot(d) < 0;
  return best;
}

namespace {
// Geglättete Normale um p: Umfeld ohne harte Knicke
Vec3f smoothNormal(const Mesh& m, const Topo& t, int f, const Vec3f& p, float r) {
  Vec3f s = Vec3f::Zero();
  const Vec3f n0 = rawNormal(m, f).normalized();
  for (int g : growRegion(m, t, f, p, r, 30, 5000)) {
    const Vec3f n = rawNormal(m, g);
    if (n.dot(n0) > 0.7f * n.norm()) s += n;
  }
  return s.squaredNorm() > 0 ? Vec3f(s.normalized()) : n0;
}
bool rayTri(const Vec3f& o, const Vec3f& d, const Vec3f& a, const Vec3f& b, const Vec3f& c, float& t) {
  const Vec3f e1 = b - a, e2 = c - a, h = d.cross(e2);
  const float det = e1.dot(h);
  if (std::fabs(det) < 1e-12f) return false;
  const float f = 1 / det;
  const Vec3f s = o - a;
  const float u = f * s.dot(h);
  if (u < -1e-6f || u > 1.000001f) return false;
  const Vec3f q = s.cross(e1);
  const float v = f * d.dot(q);
  if (v < -1e-6f || u + v > 1.000001f) return false;
  t = f * e2.dot(q);
  return t > 0;
}
}  // namespace

float wallThicknessAt(const Mesh& m, int face, const Vec3f& p) {
  if (!validFace(m, face)) return -1;
  const Topo t(m);
  const Vec3f n = smoothNormal(m, t, face, p, 2 * localEdge(m, face)), d = -n;
  if (!n.allFinite()) return -1;
  // Einzelner Strahl: alle Dreiecke direkt prüfen ist schneller als ein Suchbaum
  const float eps = std::max(1e-4f, 1e-5f * bboxOf(m.V).diag());
  float best = 1e30f;
  std::mutex mu;
  parallelRange(m.F.size(), 8192, [&](size_t a, size_t b) {
    float loc = 1e30f, x;
    for (size_t i = a; i < b; i++) {
      if ((int)i == face) continue;
      const Vec3i& f = m.F[i];
      // nur Gegenseite: Austritt aus dem Material (Normale in Strahlrichtung)
      if (rawNormal(m, (int)i).dot(d) <= 0) continue;
      if (rayTri(p, d, m.V[f[0]], m.V[f[1]], m.V[f[2]], x) && x > eps) loc = std::min(loc, x);
    }
    std::lock_guard<std::mutex> l(mu);
    best = std::min(best, loc);
  });
  return best < 1e29f ? best : -1.f;
}

float angleBetweenFaces(const Mesh& m, int f1, int f2) {
  if (!validFace(m, f1) || !validFace(m, f2)) throw Error("Winkel: Bitte zwei Flächen auswählen.");
  const Topo t(m);
  auto nrm = [&](int f) {
    const Vec3f c = (m.V[m.F[f][0]] + m.V[m.F[f][1]] + m.V[m.F[f][2]]) / 3.f;
    return smoothNormal(m, t, f, c, 2.5f * localEdge(m, f));
  };
  const Vec3d a = nrm(f1).cast<double>(), b = nrm(f2).cast<double>();
  return (float)(std::atan2(a.cross(b).norm(), a.dot(b)) * 180.0 / M_PI);
}

// ---------------------------------------------------------------------------------------------
float geodesicDistance(const Mesh& m, const Vec3f& a, int fa, const Vec3f& b, int fb, std::vector<Vec3f>* path) {
  if (path) path->clear();
  if (!validFace(m, fa) || !validFace(m, fb)) throw Error("Messen: Bitte zwei Punkte auf dem Objekt antippen.");
  if (fa == fb) {
    if (path) *path = {a, b};
    return (a - b).norm();
  }
  const Topo t(m);
  const size_t nv = m.V.size();
  // 1) Dijkstra (A*) über die Eckpunkte
  std::vector<float> dist(nv, 1e30f);
  std::vector<int> prev(nv, -1);
  using QE = std::pair<float, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
  for (int k = 0; k < 3; k++) {
    const int v = m.F[fa][k];
    dist[v] = (m.V[v] - a).norm();
    pq.push({dist[v] + (m.V[v] - b).norm(), v});
  }
  float bestEnd = 1e30f;
  int endV = -1;
  while (!pq.empty()) {
    const auto [key, v] = pq.top();
    pq.pop();
    if (key >= bestEnd) break;
    if (key > dist[v] + (m.V[v] - b).norm() + 1e-3f * (1 + key)) continue;
    for (int k = 0; k < 3; k++) if (m.F[fb][k] == v) {
      const float e = dist[v] + (m.V[v] - b).norm();
      if (e < bestEnd) { bestEnd = e; endV = v; }
    }
    for (uint32_t q = t.s[v]; q < t.s[v + 1]; q++)
      for (int k = 0; k < 3; k++) {
        const int w = m.F[t.f[q]][k];
        if (w == v) continue;
        const float d = dist[v] + (m.V[w] - m.V[v]).norm();
        if (d < dist[w]) { dist[w] = d; prev[w] = v; pq.push({d + (m.V[w] - b).norm(), w}); }
      }
  }
  if (endV < 0) return -1;  // keine Verbindung über die Oberfläche
  std::vector<Vec3f> pts;   // aktueller Weg (Polylinie auf der Oberfläche)
  std::vector<int> near;    // Eckpunkte in Wegnähe
  for (int v = endV; v >= 0; v = prev[v]) near.push_back(v);
  for (int k = 0; k < 3; k++) { near.push_back(m.F[fa][k]); near.push_back(m.F[fb][k]); }
  float best = bestEnd;
  pts.push_back(b);
  for (int v = endV; v >= 0; v = prev[v]) pts.push_back(m.V[v]);
  pts.push_back(a);
  std::reverse(pts.begin(), pts.end());

  // 2) Im Streifen um den Weg: Zwischenpunkte auf Kanten, erneut kürzester Weg; Streifen nachführen
  constexpr int S = 5;  // Zwischenpunkte je Kante
  struct EdgeRef { int a, b; };
  std::vector<EdgeRef> pathEdges;
  std::vector<float> pathT;
  for (int round = 0; round < 6; round++) {
    std::unordered_map<int, int> faceId;
    std::vector<int> faces;
    auto addAround = [&](int v) {
      for (uint32_t q = t.s[v]; q < t.s[v + 1]; q++) if (faceId.try_emplace((int)t.f[q], (int)faces.size()).second) faces.push_back((int)t.f[q]);
    };
    for (int v : near) addAround(v);
    {
      const size_t n0 = faces.size();
      for (size_t i = 0; i < n0; i++) for (int k = 0; k < 3; k++) addAround(m.F[faces[i]][k]);
    }
    // Knoten: Eckpunkte + Zwischenpunkte
    std::unordered_map<int, int> vid;
    std::unordered_map<uint64_t, int> eid;
    struct Node { Vec3f p; int a, b; float t; };
    std::vector<Node> N;
    N.push_back({a, -1, -1, 0});
    N.push_back({b, -1, -1, 0});
    std::vector<std::array<int, 6>> fn(faces.size());  // 3 Ecken + 3 Kanten (erster Zwischenpunkt)
    for (size_t i = 0; i < faces.size(); i++) {
      const Vec3i& F = m.F[faces[i]];
      for (int k = 0; k < 3; k++) {
        auto [it, fr] = vid.try_emplace(F[k], (int)N.size());
        if (fr) N.push_back({m.V[F[k]], F[k], F[k], 0});
        fn[i][k] = it->second;
      }
      for (int k = 0; k < 3; k++) {
        const int x = std::min(F[k], F[(k + 1) % 3]), y = std::max(F[k], F[(k + 1) % 3]);
        auto [it, fr] = eid.try_emplace(((uint64_t)x << 32) | (uint32_t)y, (int)N.size());
        if (fr) for (int s = 1; s <= S; s++) { const float u = (float)s / (S + 1); N.push_back({m.V[x] + u * (m.V[y] - m.V[x]), x, y, u}); }
        fn[i][3 + k] = it->second;
      }
    }
    // Knoten -> Dreiecke
    std::vector<std::vector<int>> nfOf(N.size());
    auto eachNode = [&](int i, auto&& fnc) {
      for (int k = 0; k < 3; k++) fnc(fn[i][k]);
      for (int k = 0; k < 3; k++) for (int s = 0; s < S; s++) fnc(fn[i][3 + k] + s);
      if (faces[i] == fa) fnc(0);
      if (faces[i] == fb) fnc(1);
    };
    for (size_t i = 0; i < faces.size(); i++) eachNode((int)i, [&](int n) { nfOf[n].push_back((int)i); });
    std::vector<float> d(N.size(), 1e30f);
    std::vector<int> pr(N.size(), -1);
    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
    d[0] = 0;
    q.push({(a - b).norm(), 0});
    std::vector<uint8_t> done(N.size(), 0);
    while (!q.empty()) {
      const int u = q.top().second;
      q.pop();
      if (done[u]) continue;
      done[u] = 1;
      if (u == 1) break;
      for (int i : nfOf[u]) eachNode(i, [&](int w) {
        if (done[w]) return;
        const float nd = d[u] + (N[w].p - N[u].p).norm();
        if (nd < d[w]) { d[w] = nd; pr[w] = u; q.push({nd + (N[w].p - b).norm(), w}); }
      });
    }
    if (d[1] >= 1e29f) break;
    const bool better = d[1] < best * (1 - 1e-5f);
    if (d[1] <= best) {
      best = d[1];
      pts.clear(); near.clear(); pathEdges.clear(); pathT.clear();
      for (int u = 1; u >= 0; u = pr[u]) {
        pts.push_back(N[u].p);
        pathEdges.push_back({N[u].a, N[u].b});
        pathT.push_back(N[u].t);
        if (N[u].a >= 0) { near.push_back(N[u].a); if (N[u].b != N[u].a) near.push_back(N[u].b); }
      }
      for (int k = 0; k < 3; k++) { near.push_back(m.F[fa][k]); near.push_back(m.F[fb][k]); }
      std::reverse(pts.begin(), pts.end());
      std::reverse(pathEdges.begin(), pathEdges.end());
      std::reverse(pathT.begin(), pathT.end());
    }
    if (!better) break;
  }
  // 3) Kantenpunkte stetig verschieben (abwechselnde Minimierung), Wegfolge bleibt gleich
  if (pathEdges.size() == pts.size())
    for (int it = 0; it < 200; it++) {
      float moved = 0;
      for (size_t i = 1; i + 1 < pts.size(); i++) {
        const auto& e = pathEdges[i];
        if (e.a < 0 || e.a == e.b) continue;
        const Vec3f o = m.V[e.a], u = m.V[e.b] - o;
        const float l = u.norm();
        if (!(l > 0)) continue;
        const Vec3f dir = u / l;
        // Spiegelungsprinzip nach Aufklappen beider Dreiecke um die Kante
        const float ta = dir.dot(pts[i - 1] - o), tb = dir.dot(pts[i + 1] - o);
        const float ha = (pts[i - 1] - o - ta * dir).norm(), hb = (pts[i + 1] - o - tb * dir).norm();
        if (ha + hb < 1e-9f) continue;
        const float x = std::clamp(ta + (tb - ta) * ha / (ha + hb), 0.f, l);
        const Vec3f np = o + x * dir;
        moved = std::max(moved, (np - pts[i]).norm());
        pts[i] = np;
      }
      if (moved < 1e-4f * localEdge(m, fa)) break;
    }
  double L = 0;
  for (size_t i = 0; i + 1 < pts.size(); i++) L += (pts[i + 1] - pts[i]).norm();
  if (path) *path = pts;
  return (float)L;
}

// ---------------------------------------------------------------------------------------------
// Geschlossene Konturen enden mit einer Wiederholung des ersten Punktes.
std::vector<std::vector<Vec3f>> sectionContours(const Mesh& m, const Vec3f& n0, float d0) {
  std::vector<std::vector<Vec3f>> out;
  const float nl = n0.norm();
  if (!(nl > 0) || m.empty()) return out;
  const Vec3f n = n0 / nl;
  const float d = d0 / nl;
  std::vector<float> s(m.V.size());
  parallelFor(m.V.size(), 16384, [&](size_t i) {
    s[i] = n.dot(m.V[i]) + d;
    if (s[i] == 0) s[i] = 1e-20f;  // Punkte genau in der Ebene zählen zur oberen Seite
  });
  // Je geschnittenem Dreieck eine gerichtete Strecke zwischen zwei Kantenpunkten
  std::unordered_map<uint64_t, int> pid;
  std::vector<Vec3f> P;
  std::vector<std::pair<int, int>> seg;
  auto cut = [&](int a, int b) {
    if (a > b) std::swap(a, b);
    auto [it, fr] = pid.try_emplace(((uint64_t)a << 32) | (uint32_t)b, (int)P.size());
    if (fr) P.push_back(m.V[a] + (m.V[b] - m.V[a]) * std::clamp(s[a] / (s[a] - s[b]), 0.f, 1.f));
    return it->second;
  };
  for (auto& f : m.F) {
    const bool p[3] = {s[f[0]] > 0, s[f[1]] > 0, s[f[2]] > 0};
    if (p[0] == p[1] && p[1] == p[2]) continue;
    int in = -1, ou = -1;
    for (int k = 0; k < 3; k++) {
      if (p[k] && !p[(k + 1) % 3]) in = cut(f[k], f[(k + 1) % 3]);
      if (!p[k] && p[(k + 1) % 3]) ou = cut(f[k], f[(k + 1) % 3]);
    }
    if (in >= 0 && ou >= 0) seg.push_back({in, ou});
  }
  // Verketten: bevorzugt in Laufrichtung, sonst beliebig (uneinheitlich orientierte Netze)
  std::vector<std::vector<int>> inc(P.size());
  for (size_t i = 0; i < seg.size(); i++) { inc[seg[i].first].push_back((int)i); inc[seg[i].second].push_back((int)i); }
  std::vector<uint8_t> used(seg.size(), 0);
  auto step = [&](int& cur) {
    int pick = -1;
    for (int i : inc[cur]) if (!used[i] && seg[i].first == cur) { pick = i; break; }
    if (pick < 0) for (int i : inc[cur]) if (!used[i]) { pick = i; break; }
    if (pick < 0) return false;
    used[pick] = 1;
    cur = seg[pick].first == cur ? seg[pick].second : seg[pick].first;
    return true;
  };
  auto trace = [&](int start) {
    std::vector<Vec3f> c{P[start]};
    int cur = start;
    while (step(cur)) {
      if ((P[cur] - c.back()).squaredNorm() > 1e-14f || cur == start) c.push_back(P[cur]);
      if (cur == start) break;
    }
    if (c.size() >= 2) out.push_back(std::move(c));
  };
  for (size_t v = 0; v < P.size(); v++) if (inc[v].size() == 1 && !used[inc[v][0]]) trace((int)v);  // offene Enden zuerst
  for (size_t i = 0; i < seg.size(); i++) if (!used[i]) trace(seg[i].first);
  std::stable_sort(out.begin(), out.end(), [](const std::vector<Vec3f>& a, const std::vector<Vec3f>& b) { return a.size() > b.size(); });
  return out;
}

DeviationStats deviationStats(const std::vector<float>& dev, int bins, float range) {
  DeviationStats r;
  std::vector<float> a;
  a.reserve(dev.size());
  double s = 0, sa = 0, s2 = 0;
  for (float v : dev) {
    if (!std::isfinite(v)) continue;
    a.push_back(std::fabs(v));
    s += v; sa += std::fabs(v); s2 += (double)v * v;
    r.maxPos = std::max(r.maxPos, v);
    r.maxNeg = std::min(r.maxNeg, v);
  }
  r.count = a.size();
  bins = std::max(1, bins);
  r.histogram.assign(bins, 0);
  if (!(range > 0)) range = std::max(1e-6f, std::max(r.maxPos, -r.maxNeg));
  r.histLo = -range;
  r.histHi = range;
  if (a.empty()) return r;
  r.mean = (float)(s / a.size());
  r.meanAbs = (float)(sa / a.size());
  r.rms = (float)std::sqrt(s2 / a.size());
  const size_t k = std::min(a.size() - 1, (size_t)(0.95 * a.size()));
  std::nth_element(a.begin(), a.begin() + k, a.end());
  r.p95 = a[k];
  // Werte außerhalb des Bereichs landen in den Randklassen
  for (float v : dev) if (std::isfinite(v)) r.histogram[std::clamp((int)std::floor((v + range) / (2 * range) * bins), 0, bins - 1)]++;
  return r;
}
}  // namespace scany

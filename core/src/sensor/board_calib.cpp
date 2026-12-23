#include "sensor/board_calib.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <numeric>

#include "base/parallel.h"
namespace scany {
void DepthCorrection::unwarp(ImageU16& raw, const RigModel& m, const DepthLaw& l) const {
  if (!warps()) return;
  const double g = l.a / k;
  parallelFor(raw.h, 16, [&](size_t y) {
    auto* r = raw.row((int)y);
    const double v = ((double)y - m.cy) / m.fy, c = q[2] * v * v * g, b = q[1] * v * g, a = q[0] * g;
    for (int x = 0; x < raw.w; x++) if (r[x]) {
      const double u = (x - m.cx) / m.fx, d = r[x] + a * u * u + b * u + c;
      r[x] = (uint16_t)std::clamp(d + 0.5, 1., 65534.);
    }
  });
}

namespace {
/// Verzeichnung der Farbkamera umkehren.
Vec3d colorRay(const RigModel& c, float u, float v) {
  const double xd = (u - c.ccx) / c.cfx, yd = (v - c.ccy) / c.cfy; double x = xd, y = yd;
  for (int i = 0; i < 20; i++) {
    double r2 = x * x + y * y, rad = (1 + r2 * (c.cd[0] + r2 * (c.cd[1] + r2 * c.cd[2]))) / (1 + r2 * (c.cd[3] + r2 * (c.cd[4] + r2 * c.cd[5])));
    double nx = (xd - 2 * c.cd[6] * x * y - c.cd[7] * (r2 + 2 * x * x)) / rad, ny = (yd - c.cd[6] * (r2 + 2 * y * y) - 2 * c.cd[7] * x * y) / rad;
    x = nx; y = ny;
  }
  return {x, y, 1};
}
/// Punkte einem regelmässigen Raster (rechtwinklig oder versetzt) zuordnen.
std::vector<int> lattice(const std::vector<Vec2f>& P, std::vector<Eigen::Vector2i>& ij) {
  const int n = (int)P.size();
  std::vector<int> best;
  if (n < 6) return best;
  std::vector<float> nn(n, 1e9f);
  for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) if (i != j) nn[i] = std::min(nn[i], (P[i] - P[j]).norm());
  std::vector<float> s = nn; std::nth_element(s.begin(), s.begin() + n / 2, s.end());
  const float p = s[n / 2];
  if (!(p > 0.5f)) return best;
  // Startpunkte aus der Mitte
  Vec2f c = Vec2f::Zero(); for (auto& q : P) c += q; c /= (float)n;
  std::vector<int> o(n); std::iota(o.begin(), o.end(), 0);
  std::sort(o.begin(), o.end(), [&](int a, int b) { return (P[a] - c).squaredNorm() < (P[b] - c).squaredNorm(); });
  for (int t = 0; t < std::min(n, 12); t++) {
    const int i0 = o[t]; std::vector<Vec2f> d;
    for (int j = 0; j < n; j++) if (j != i0 && (P[j] - P[i0]).norm() < 1.25f * p) d.push_back(P[j] - P[i0]);
    if (d.size() < 2) continue;
    Vec2f a = d[0], b = Vec2f::Zero(); float bc = 0.75f;
    for (auto& q : d) { float cs = std::fabs(q.dot(a)) / (q.norm() * a.norm()); if (cs < bc) { bc = cs; b = q; } }
    if (b.isZero()) continue;
    std::vector<Eigen::Vector2i> id(n); std::vector<uint8_t> has(n, 0); std::vector<int> qv{i0};
    has[i0] = 1; id[i0] = {0, 0};
    for (size_t h = 0; h < qv.size(); h++) {
      const int i = qv[h];
      for (int j = 0; j < n; j++) if (!has[j]) {
        Vec2f v = P[j] - P[i];
        const Vec2f st[4] = {a, -a, b, -b}; const Eigen::Vector2i di[4] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        for (int k = 0; k < 4; k++) if ((v - st[k]).norm() < 0.16f * p) { has[j] = 1; id[j] = id[i] + di[k]; qv.push_back(j); break; }
      }
    }
    if (qv.size() > best.size()) { best = qv; ij = id; }
    if (best.size() > 0.8f * n) break;
  }
  return best;
}
struct Fit { double pitch = 0, rms = 0; };
/// Punktabstand für eine Ebene L·X = 1.
Fit pitchOf(const BoardView& v, const Vec3d& L) {
  Fit f; const int n = (int)v.ray.size();
  Eigen::MatrixXd A(n, 3), Y(n, 3);
  for (int i = 0; i < n; i++) { double t = (1 - L.dot(v.origin)) / L.dot(v.ray[i]); Vec3d X = v.origin + v.ray[i] * t; A.row(i) << v.ij[i].x(), v.ij[i].y(), 1; Y.row(i) = X.transpose(); }
  Eigen::Matrix3d N = A.transpose() * A; Eigen::MatrixXd S = N.ldlt().solve(A.transpose() * Y);
  f.pitch = 0.5 * (S.row(0).norm() + S.row(1).norm());
  f.rms = std::sqrt((A * S - Y).squaredNorm() / n);
  return f;
}
}  // namespace

std::optional<BoardView> analyseBoard(const ImageF& z, const RigModel& m, const Image<Vec2f>& uv, const ImageU8& gray, float s, std::string* why, std::vector<Marker2D>* seen) {
  auto no = [&](const char* t) -> std::optional<BoardView> { if (why) *why = t; return {}; };
  if (gray.empty() || !m.hasColor) return no("Kein Farbbild: Farbe einschalten");
  // helle Punkte auf dunklem Grund oder umgekehrt
  auto a = detectMarkers(gray, 2.5f * std::max(1.f, s), 70 * s, 600);
  ImageU8 inv(gray.w, gray.h); for (size_t i = 0; i < inv.px.size(); i++) inv.px[i] = 255 - gray.px[i];
  auto b = detectMarkers(inv, 2.5f * std::max(1.f, s), 70 * s, 600);
  std::vector<Marker2D>& d = a.size() >= b.size() ? a : b;
  for (auto& q : d) { q.u = (q.u + .5f) / s - .5f; q.v = (q.v + .5f) / s - .5f; q.r /= s; }
  if (seen) *seen = d;
  if (d.size() < 9) return no("Punkte der Platte nicht erkannt: Platte ganz ins Bild, für gleichmässiges Licht sorgen");
  // Bereich der Platte = Hülle der Punkte (nach Richtungen)
  constexpr int K = 16; float hi[K]; std::fill(hi, hi + K, -1e9f);
  auto dirU = [](int k) { return std::cos(k * 2 * (float)M_PI / K); }; auto dirV = [](int k) { return std::sin(k * 2 * (float)M_PI / K); };
  // einzelne Fehlfunde fernab des Rasters nicht mitnehmen: nur Punkte mit ähnlicher Grösse und Nachbarn
  std::vector<float> rs; for (auto& q : d) rs.push_back(q.r); std::nth_element(rs.begin(), rs.begin() + rs.size() / 2, rs.end()); const float rm = rs[rs.size() / 2];
  std::vector<Marker2D> g;
  // Massstab ist der übliche Abstand zum nächsten Nachbarn (nicht die Punktgrösse: Platten mit kleinen Punkten und weitem Raster,
  // wie die des CR-Scan Otter, fielen sonst ganz heraus). Deutlich grössere Punkte sind Orientierungsmarken neben dem Raster.
  std::vector<float> nn(d.size(), 1e9f);
  for (size_t i = 0; i < d.size(); i++) for (size_t j = 0; j < d.size(); j++) if (i != j) nn[i] = std::min(nn[i], std::hypot(d[i].u - d[j].u, d[i].v - d[j].v));
  std::vector<float> ns = nn; std::nth_element(ns.begin(), ns.begin() + ns.size() / 2, ns.end()); const float dm = ns[ns.size() / 2];
  for (auto& q : d) {
    if (q.r > 1.3f * rm || q.r < 0.45f * rm) continue;
    int near = 0; for (auto& p : d) if (&p != &q && std::hypot(p.u - q.u, p.v - q.v) < 1.7f * dm) near++;
    if (near >= 2) g.push_back(q);
  }
  if (g.size() < 9) return no("Zu wenige Punkte erkannt: Platte näher an die Bildmitte, Spiegelungen vermeiden");
  for (auto& q : g) for (int k = 0; k < K; k++) hi[k] = std::max(hi[k], q.u * dirU(k) + q.v * dirV(k));
  struct S { double x, y, r; };
  std::vector<S> p; double x0 = 1e9, x1 = -1e9;
  for (int y = 0; y < z.h; y++) for (int x = 0; x < z.w; x++) {
    const float d0 = z.at(x, y); if (d0 <= 0) continue;
    const Vec2f& q = uv.at(x, y); if (q.x() < 0) continue;
    bool in = true; for (int k = 0; k < K && in; k++) in = q.x() * dirU(k) + q.y() * dirV(k) <= hi[k];
    if (!in) continue;
    p.push_back({(x - m.cx) / m.fx, (y - m.cy) / m.fy, 1. / d0});
    x0 = std::min(x0, p.back().x); x1 = std::max(x1, p.back().x);
  }
  if (p.size() < 1500) return no("Zu wenig Tiefe auf der Platte: Abstand und Belichtung prüfen");
  // Ebene (linear in 1/z) mit Wölbung, robust
  BoardView V; Eigen::Matrix<double, 6, 1> w = Eigen::Matrix<double, 6, 1>::Zero(); std::vector<double> r(p.size()); double lim = 1e9;
  for (int it = 0; it < 6; it++) {
    V.A.setZero(); V.b.setZero(); V.c = V.n = 0;
    for (size_t i = 0; i < p.size(); i++) {
      if (it && std::fabs(r[i]) > lim) continue;
      Eigen::Matrix<double, 6, 1> f; f << p[i].x, p[i].y, 1, p[i].x * p[i].x, p[i].x * p[i].y, p[i].y * p[i].y;
      V.A.selfadjointView<Eigen::Lower>().rankUpdate(f); V.b += f * p[i].r; V.c += p[i].r * p[i].r; V.n++;
    }
    V.A = Eigen::Matrix<double, 6, 6>(V.A.selfadjointView<Eigen::Lower>());
    if (V.n < 1000) return no("Die Platte liegt nicht eben im Bild");
    Eigen::Matrix<double, 6, 6> R = V.A; for (int k = 3; k < 6; k++) R(k, k) += 1e-6 * V.n;
    w = R.ldlt().solve(V.b);
    std::vector<double> q(p.size());
    for (size_t i = 0; i < p.size(); i++) { r[i] = p[i].r - (w[0] * p[i].x + w[1] * p[i].y + w[2] + w[3] * p[i].x * p[i].x + w[4] * p[i].x * p[i].y + w[5] * p[i].y * p[i].y); q[i] = std::fabs(r[i]); }
    std::nth_element(q.begin(), q.begin() + q.size() / 2, q.end());
    lim = std::max(4.4 * q[q.size() / 2], 1e-7);
  }
  if (V.n < 0.6 * p.size()) return no("Die Platte ist verdeckt oder nicht eben");
  Eigen::Matrix<double, 3, 3> A3 = V.A.topLeftCorner<3, 3>(); Vec3d L = A3.ldlt().solve(V.b.head<3>());
  V.distance = (float)(1 / L.norm()); V.tilt = (float)(std::acos(std::clamp(std::fabs(L.z()) / L.norm(), 0., 1.)) * 57.29578);
  V.extent = (float)((x1 - x0) * m.fx / m.w);
  V.z4 = 1 / (L.z() * L.z());
  // Rasterpunkte auf der Ebene
  Mat3d Rt = m.R.cast<double>().transpose(); V.origin = -(Rt * m.T.cast<double>());
  Vec3d nz = L.normalized(), ex = Vec3d(1, 0, 0); ex = (ex - nz * nz.x()).normalized(); Vec3d ey = nz.cross(ex);
  std::vector<Vec2f> P; std::vector<Vec3d> ray;
  for (auto& q : g) { Vec3d rr = Rt * colorRay(m, q.u, q.v); double t = (1 - L.dot(V.origin)) / L.dot(rr); Vec3d X = V.origin + rr * t; P.push_back(Vec2f((float)X.dot(ex), (float)X.dot(ey))); ray.push_back(rr); }
  std::vector<Eigen::Vector2i> ij; auto use = lattice(P, ij);
  if (use.size() < 9) return no("Kein regelmässiges Punktraster erkannt: Ist das die Kalibrierplatte?");
  int i0 = 1 << 20, i1 = -i0, j0 = i0, j1 = -i0;
  for (int i : use) { V.ray.push_back(ray[i]); V.ij.push_back(ij[i]); i0 = std::min(i0, ij[i].x()); i1 = std::max(i1, ij[i].x()); j0 = std::min(j0, ij[i].y()); j1 = std::max(j1, ij[i].y()); }
  if (i1 - i0 < 2 || j1 - j0 < 2) return no("Mehr von der Platte ins Bild nehmen");
  Fit f = pitchOf(V, L);
  // einzelne verrutschte Zuordnungen entfernen
  if (f.rms > 0.06 * f.pitch) return no("Punkte unscharf: Scanner ruhig halten");
  V.dots = (int)V.ray.size();
  if (why) why->clear();
  return V;
}

BoardResult solveBoard(const std::vector<BoardView>& v, double pitch) {
  BoardResult R; R.views = (int)v.size(); R.absolute = pitch > 0;
  if (v.size() < 6) { R.message = "Zu wenige Aufnahmen"; return R; }
  R.zMin = 1e9; for (auto& q : v) { R.zMin = std::min(R.zMin, (double)q.distance); R.zMax = std::max(R.zMax, (double)q.distance); }
  if (R.zMax < 1.25 * R.zMin) { R.message = "Die Abstände liegen zu nah beieinander"; return R; }
  // Wölbung gemeinsam über alle Aufnahmen (Ebenen herausgerechnet)
  Mat3d S = Mat3d::Zero(); Vec3d t = Vec3d::Zero(); double ssq = 0, nAll = 0;
  for (auto& q : v) {
    Mat3d A = q.A.topLeftCorner<3, 3>(), B = q.A.topRightCorner<3, 3>(), D = q.A.bottomRightCorner<3, 3>(); auto s = A.ldlt();
    S += D - B.transpose() * s.solve(B); t += q.b.tail<3>() - B.transpose() * s.solve(q.b.head<3>());
    ssq += q.c - q.b.head<3>().dot(s.solve(q.b.head<3>())); nAll += q.n;
  }
  const double sig2 = ssq / nAll; Mat3d Sr = S; for (int k = 0; k < 3; k++) Sr(k, k) += sig2 / (2e-4 * 2e-4) * (double)v.size();   // schwache Annahme: Wölbung klein
  Vec3d w = Sr.ldlt().solve(t);
  float ext = 0; for (auto& q : v) ext = std::max(ext, q.extent);
  if (ext < 0.35f) w.setZero();                                // Platte deckt zu wenig vom Bild ab, um die Ränder zu beurteilen
  // Güte der Ebenen in mm
  auto flat = [&](const Vec3d& c) { double s = 0, n = 0; for (auto& q : v) { Vec3d b = q.b.head<3>() - q.A.topRightCorner<3, 3>() * c; double cc = q.c - 2 * c.dot(q.b.tail<3>()) + c.dot(q.A.bottomRightCorner<3, 3>() * c); Mat3d A = q.A.topLeftCorner<3, 3>(); s += std::max(0., cc - b.dot(A.ldlt().solve(b))) * q.z4 * q.z4; n += q.n; } return std::sqrt(s / n); };
  R.flatBefore = flat(Vec3d::Zero()); R.flatAfter = flat(w);
  if (R.flatAfter > 0.985 * R.flatBefore) { w.setZero(); R.flatAfter = R.flatBefore; }
  std::vector<Vec3d> L, L0;
  for (auto& q : v) { Mat3d A = q.A.topLeftCorner<3, 3>(); auto s = A.ldlt(); L0.push_back(s.solve(q.b.head<3>())); L.push_back(s.solve(q.b.head<3>() - q.A.topRightCorner<3, 3>() * w)); }
  auto at = [&](double k, double e, size_t i) { return pitchOf(v[i], k * L[i] + Vec3d(0, 0, e)).pitch; };
  double p0 = 0; for (size_t i = 0; i < v.size(); i++) p0 += pitchOf(v[i], L0[i]).pitch; p0 /= (double)v.size();
  R.pitchMeasured = p0;
  if (pitch > 0 && std::fabs(p0 / pitch - 1) > 0.08) { R.message = "Der Punktabstand passt nicht zur Messung: gemessen rund " + [&] { char b[32]; snprintf(b, sizeof b, "%.2f", p0); std::string s = b; for (auto& c : s) if (c == '.') c = ','; return s; }() + " mm. Bitte Eingabe prüfen."; return R; }
  // Gauss-Newton: (k, e) bei bekanntem Punktabstand, sonst (P, e)
  double k = 1, e = 0, P = pitch > 0 ? pitch : p0;
  for (int it = 0; it < 12; it++) {
    Eigen::Matrix2d H = Eigen::Matrix2d::Zero(); Eigen::Vector2d g = Eigen::Vector2d::Zero();
    std::vector<double> r(v.size()); std::vector<double> ar;
    for (size_t i = 0; i < v.size(); i++) { r[i] = at(k, e, i) - P; ar.push_back(std::fabs(r[i])); }
    std::nth_element(ar.begin(), ar.begin() + ar.size() / 2, ar.end()); const double sc = std::max(3 * ar[ar.size() / 2], 1e-4 * P);
    for (size_t i = 0; i < v.size(); i++) {
      Eigen::Vector2d J; J[1] = (at(k, e + 1e-6, i) - at(k, e - 1e-6, i)) / 2e-6 * 1e-4;     // e in 1e-4/mm für die Kondition
      J[0] = pitch > 0 ? (at(k + 1e-4, e, i) - at(k - 1e-4, e, i)) / 2e-4 : -1;
      const double wt = std::fabs(r[i]) < sc ? 1 : sc / std::fabs(r[i]);
      H += wt * J * J.transpose(); g += wt * J * r[i];
    }
    Eigen::Vector2d d = H.ldlt().solve(g); if (!d.allFinite()) { R.message = "Die Auswertung ist fehlgeschlagen"; return R; }
    if (pitch > 0) k -= d[0]; else P -= d[0];
    e -= d[1] * 1e-4;
    if (d.norm() < 1e-9) break;
  }
  R.pitch = P;
  const double zm = std::sqrt(R.zMin * R.zMax);
  if (std::fabs(k - 1 + e * zm) > 0.08 || std::fabs(e) * zm > 0.25 || std::fabs(k - 1) > 0.25) { R.message = "Das Ergebnis ist unplausibel. Punktabstand prüfen und die Kalibrierung wiederholen."; return R; }
  double sb = 0, sa = 0, mx = 0;
  for (size_t i = 0; i < v.size(); i++) { double b = std::fabs(pitchOf(v[i], L0[i]).pitch / P - 1), a = std::fabs(at(k, e, i) / P - 1); sb += b; sa += a; mx = std::max(mx, a); }
  R.scaleBefore = 100 * sb / v.size(); R.scaleAfter = 100 * sa / v.size(); R.maxAfter = 100 * mx;
  R.corr.k = k; R.corr.e = e; for (int i = 0; i < 3; i++) R.corr.q[i] = -k * w[i];
  R.ok = true;
  return R;
}
}  // namespace scany

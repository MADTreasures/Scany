// Tests der Registrierung mit synthetischen Teilansichten.
#include <algorithm>
#include <random>

#include "check.h"
#include "reg/registration.h"
using namespace scany;

namespace {
std::mt19937 rng(7);
float uni(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); }
float gauss(float s) { return std::normal_distribution<float>(0, s)(rng); }
Vec3f dirRand() { Vec3f v(gauss(1), gauss(1), gauss(1)); return v.normalized(); }

// Unregelmäßiger, sternförmiger Körper aus Beulen (Größe ~ 2*R)
struct Blob {
  float R;
  std::vector<Vec3f> d;
  std::vector<float> a, k;
  explicit Blob(float R_, int bumps = 26) : R(R_) {
    std::mt19937 g(99);
    std::normal_distribution<float> N(0, 1);
    std::uniform_real_distribution<float> U(0, 1);
    for (int i = 0; i < bumps; i++) {
      d.push_back(Vec3f(N(g), N(g), N(g)).normalized());
      a.push_back((U(g) < 0.35f ? -1.f : 1.f) * (0.08f + 0.17f * U(g)));
      k.push_back(8 + 40 * U(g));
    }
  }
  float r(const Vec3f& u) const {
    float s = 1 + 0.15f * u.x() * u.x() - 0.1f * u.y();
    for (size_t i = 0; i < d.size(); i++) s += a[i] * std::exp(k[i] * (u.dot(d[i]) - 1));
    return R * s;
  }
  Vec3f p(const Vec3f& u) const { return u * r(u); }
  Vec3f n(const Vec3f& u) const {
    const Vec3f a1 = u.unitOrthogonal(), b1 = u.cross(a1);
    const float e = 1e-2f;
    const Vec3f da = p((u + e * a1).normalized()) - p((u - e * a1).normalized());
    const Vec3f db = p((u + e * b1).normalized()) - p((u - e * b1).normalized());
    return da.cross(db).normalized();
  }
};

// Teilansicht aus Richtung view: sichtbar, wenn Normale und Richtung zur Kamera zeigen
PointCloud view(const Blob& b, const Vec3f& dir, size_t n, float noise, bool normals, float cone = 0.15f) {
  PointCloud c;
  while (c.P.size() < n) {
    const Vec3f u = dirRand();
    if (u.dot(dir) < cone) continue;
    const Vec3f nn = b.n(u);
    if (nn.dot(dir) < 0.2f) continue;
    c.P.push_back(b.p(u) + nn * gauss(noise));
    if (normals) c.N.push_back((nn + Vec3f(gauss(0.05f), gauss(0.05f), gauss(0.05f))).normalized());
  }
  return c;
}
Pose randPose(float t) {
  Pose T = Pose::Identity();
  T.linear() = Eigen::Quaternionf(gauss(1), gauss(1), gauss(1), gauss(1)).normalized().toRotationMatrix();
  T.translation() = Vec3f(uni(-t, t), uni(-t, t), uni(-t, t));
  return T;
}
Pose smallPose(float deg, float t) {
  Pose T = Pose::Identity();
  T.linear() = Eigen::AngleAxisf(deg * (float)M_PI / 180, dirRand()).toRotationMatrix();
  T.translation() = t * dirRand();
  return T;
}
PointCloud moved(PointCloud c, const Pose& T) {
  for (auto& p : c.P) p = T * p;
  for (auto& n : c.N) n = T.linear() * n;
  return c;
}
float rotErr(const Pose& A, const Pose& B) {
  Eigen::AngleAxisf a(A.linear().transpose() * B.linear());
  return std::fabs(a.angle()) * 180 / (float)M_PI;
}
// mittlerer Punktfehler zwischen zwei Lagen
float poseErr(const PointCloud& c, const Pose& A, const Pose& B) {
  double s = 0;
  for (size_t i = 0; i < c.size(); i += 50) s += (A * c.P[i] - B * c.P[i]).norm();
  return (float)(s / ((c.size() + 49) / 50));
}
double secs(const std::function<void()>& f) {
  auto t0 = std::chrono::steady_clock::now();
  f();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

TEST(icp_basic) {
  Blob b(50);
  const PointCloud d = view(b, Vec3f(0, 0, 1), 120000, 0.05f, true);
  const PointCloud s0 = view(b, Vec3f(0.5f, 0.2f, 1).normalized(), 100000, 0.05f, true);
  for (int k = 0; k < 4; k++) {
    const Pose M = smallPose(5, 3);  // Quelle verschoben
    const PointCloud s = moved(s0, M);
    IcpOptions o;
    o.maxDist = 8;
    RegResult r;
    const double t = secs([&] { r = icp(s, d, Pose::Identity(), o); });
    const float e = poseErr(s, r.T, M.inverse());
    printf("  icp: Fehler %.4f mm, %.3f Grad, fitness %.2f, rmse %.3f, %.2f s\n", e, rotErr(r.T, M.inverse()), r.fitness, r.rmse, t);
    CHECK(r.ok);
    CHECK(e < 0.05f);
    CHECK(r.fitness > 0.6f);
    CHECK(r.rmse < 0.15f);
  }
}
TEST(icp_without_normals_and_point_to_point) {
  Blob b(50);
  const PointCloud d = view(b, Vec3f(0, 0, 1), 60000, 0.05f, false);
  const Pose M = smallPose(4, 2);
  const PointCloud s = moved(view(b, Vec3f(0.3f, 0, 1).normalized(), 60000, 0.05f, false), M);
  IcpOptions o;
  RegResult r = icp(s, d, Pose::Identity(), o);
  CHECK(r.ok);
  CHECK(poseErr(s, r.T, M.inverse()) < 0.08f);
  o.pointToPlane = false;
  o.iterations = 80;
  r = icp(s, d, Pose::Identity(), o);
  printf("  Punkt-zu-Punkt: Fehler %.3f mm\n", poseErr(s, r.T, M.inverse()));
  CHECK(poseErr(s, r.T, M.inverse()) < 0.4f);
}
TEST(icp_plane_is_not_ok) {
  auto plane = [&](float nz, bool nrm) {
    PointCloud c;
    for (int i = 0; i < 60000; i++) {
      c.P.push_back(Vec3f(uni(-80, 80), uni(-80, 80), gauss(nz)));
      if (nrm) c.N.push_back(Vec3f(gauss(0.05f), gauss(0.05f), 1).normalized());
    }
    return c;
  };
  for (bool nrm : {true, false}) {
    const PointCloud a = plane(0.05f, nrm), b = plane(0.05f, nrm);
    Pose T = Pose::Identity();
    T.translation() = Vec3f(3, 2, 1);
    const RegResult r = icp(a, b, T, {});
    CHECK(!r.ok);
    // darf nicht weglaufen, soll aber die bestimmte Richtung (z) ausgleichen
    CHECK((r.T.translation() - Vec3f(3, 2, 0)).norm() < 0.5f);
  }
}
TEST(icp_no_overlap) {
  Blob b(50);
  const PointCloud d = view(b, Vec3f(0, 0, 1), 20000, 0.05f, true);
  Pose T = Pose::Identity();
  T.translation() = Vec3f(500, 0, 0);
  CHECK(!icp(d, d, T, {}).ok);
  CHECK(!icp(PointCloud(), d, T, {}).ok);
}
TEST(icp_color_on_plane) {
  auto colAt = [](float x, float y) {
    const float v = 0.5f + 0.25f * std::sin(x * 0.21f) * std::cos(y * 0.17f) + 0.2f * std::sin(0.11f * x + 0.23f * y);
    const uint8_t c = (uint8_t)std::clamp(v * 255, 0.f, 255.f);
    return Rgba{c, c, c, 255};
  };
  PointCloud a, b;
  for (int i = 0; i < 60000; i++) {
    const Vec3f p(uni(-80, 80), uni(-80, 80), 0), q(uni(-80, 80), uni(-80, 80), 0);
    a.P.push_back(p + Vec3f(0, 0, gauss(0.03f))); a.N.push_back(Vec3f::UnitZ()); a.C.push_back(colAt(p.x(), p.y()));
    b.P.push_back(q + Vec3f(0, 0, gauss(0.03f))); b.N.push_back(Vec3f::UnitZ()); b.C.push_back(colAt(q.x(), q.y()));
  }
  Pose M = Pose::Identity();
  M.translation() = Vec3f(1.5f, -1, 0.5f);
  M.linear() = Eigen::AngleAxisf(0.02f, Vec3f::UnitZ()).toRotationMatrix();
  IcpOptions o;
  o.useColor = true;
  const RegResult r = icp(moved(a, M), b, Pose::Identity(), o);
  printf("  Farb-ICP Ebene: Fehler %.3f mm ok=%d\n", poseErr(a, r.T * M, Pose::Identity()), r.ok);
  CHECK(poseErr(a, r.T * M, Pose::Identity()) < 0.1f);
}
TEST(icp_million) {
  Blob b(50);
  PointCloud d = view(b, Vec3f(0, 0, 1), 250000, 0.05f, true);
  const size_t n = d.size();
  for (int k = 0; k < 3; k++) for (size_t i = 0; i < n; i++) {
    d.P.push_back(d.P[i] + 0.1f * dirRand().cross(d.N[i]));
    d.N.push_back(d.N[i]);
  }
  const Pose M = smallPose(3, 2);
  const PointCloud s = moved(d, M);
  RegResult r;
  const double t = secs([&] { r = icp(s, d, Pose::Identity(), {}); });
  printf("  1M Punkte: Fehler %.4f mm, %.2f s\n", poseErr(s, r.T, M.inverse()), t);
  CHECK(r.ok);
  CHECK(poseErr(s, r.T, M.inverse()) < 0.05f);
}

TEST(global_partial) {
  struct Case { float R, ang, noise; bool nrm; };
  // Blickwinkelunterschied -> Überlappung; Größen 20 mm bis 1 m
  const Case cs[] = {{50, 40, 0.1f, true}, {50, 75, 0.1f, true}, {10, 60, 0.04f, true}, {400, 60, 0.8f, true}, {50, 95, 0.1f, true}, {50, 60, 0.1f, false}, {50, 90, 0.1f, false}};
  for (auto& c : cs) {
    Blob b(c.R);
    const Vec3f v0 = dirRand(), ax = v0.unitOrthogonal();
    const Vec3f v1 = Eigen::AngleAxisf(c.ang * (float)M_PI / 180, ax) * v0;
    const PointCloud d = view(b, v0, 200000, c.noise, c.nrm), s0 = view(b, v1, 200000, c.noise, c.nrm);
    size_t ov = 0;
    for (size_t i = 0; i < s0.size(); i += 20) { const Vec3f u = s0.P[i].normalized(); ov += u.dot(v0) > 0.15f && b.n(u).dot(v0) > 0.2f; }
    const float over = (float)ov / (s0.size() / 20);
    const Pose M = randPose(3 * c.R);
    const PointCloud s = moved(s0, M);
    RegResult r;
    const double t = secs([&] { r = registerGlobal(s, d); });
    const float e = poseErr(s, r.T, M.inverse());
    printf("  R=%.0f Winkel %.0f Überlappung %.0f%% Normalen %d: Fehler %.4f mm, %.2f Grad, fitness %.2f, ok=%d, %.2f s\n", c.R, c.ang, 100 * over, c.nrm, e, rotErr(r.T, M.inverse()), r.fitness, r.ok, t);
    CHECK(r.ok);
    CHECK(e < 0.01f * c.R);
    CHECK(t < 60);  // großzügig: Testrechner kann ausgelastet sein
  }
}
TEST(global_unrelated_not_ok) {
  // Gegenüberliegende Seiten ohne Überlappung dürfen nicht als Erfolg gemeldet werden
  Blob b(50);
  int wrong = 0;
  for (int k = 0; k < 3; k++) {
    const Vec3f v = dirRand();
    const PointCloud d = view(b, v, 60000, 0.1f, true, 0.3f), s = moved(view(b, -v, 60000, 0.1f, true, 0.3f), randPose(100));
    const RegResult r = registerGlobal(s, d);
    if (r.ok) wrong++;
  }
  printf("  falsch gemeldete Erfolge: %d von 3\n", wrong);
  CHECK(wrong == 0);
}

TEST(points_and_degenerate) {
  std::vector<Vec3f> a{{0, 0, 0}, {30, 0, 0}, {0, 20, 0}, {5, 5, 12}}, b;
  const Pose T = randPose(100);
  for (auto& p : a) b.push_back(T * p);
  const RegResult r = registerPoints(a, b);
  CHECK(r.ok);
  CHECK(r.rmse < 1e-3f);
  CHECK((r.T * a[3] - b[3]).norm() < 1e-3f);
  CHECK(!registerPoints({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}).ok);
  CHECK(!registerPoints({{0, 0, 0}, {1, 0, 0}}, {{0, 0, 0}, {1, 0, 0}}).ok);
}
TEST(markers) {
  int bad = 0;
  double tmax = 0;
  for (int k = 0; k < 40; k++) {
    // gemeinsame Marker + je Seite zusätzliche Marker
    const int common = 4 + k % 8, extra = 3 + k % 12;
    std::vector<Vec3f> a, b;
    const Pose T = randPose(200);
    for (int i = 0; i < common; i++) {
      const Vec3f p(uni(-80, 80), uni(-80, 80), uni(-30, 30));
      a.push_back(p + Vec3f(gauss(0.1f), gauss(0.1f), gauss(0.1f)));
      b.push_back(T * p + Vec3f(gauss(0.1f), gauss(0.1f), gauss(0.1f)));
    }
    for (int i = 0; i < extra; i++) {
      a.push_back(Vec3f(uni(-150, 150), uni(-150, 150), uni(-50, 50)));
      b.push_back(T * Vec3f(uni(-150, 150), uni(-150, 150), uni(-50, 50)));
    }
    std::shuffle(b.begin(), b.end(), rng);
    RegResult r;
    tmax = std::max(tmax, secs([&] { r = registerMarkers(a, b, 0.6f); }));
    const bool right = (r.T * a[0] - T * a[0]).norm() < 0.6f && rotErr(r.T, T) < 1.f;
    if (common >= 5 && !(r.ok && right)) { bad++; printf("  Fall %d: common %d extra %d ok=%d right=%d\n", k, common, extra, r.ok, right); }
    if (r.ok && !right) bad++;
  }
  printf("  Marker: %d Fehler, max %.1f ms\n", bad, tmax * 1000);
  CHECK(bad == 0);
  // viele Marker
  std::vector<Vec3f> a, b;
  const Pose T = randPose(300);
  for (int i = 0; i < 150; i++) {
    const Vec3f p(uni(-300, 300), uni(-300, 300), uni(-100, 100));
    if (p.x() < 60) a.push_back(p + Vec3f(gauss(0.05f), gauss(0.05f), gauss(0.05f)));
    if (p.x() > -60) b.push_back(T * p);
  }
  RegResult r;
  const double t = secs([&] { r = registerMarkers(a, b, 0.5f); });
  printf("  %zu/%zu Marker: ok=%d, fitness %.2f, rmse %.3f, %.2f s\n", a.size(), b.size(), r.ok, r.fitness, r.rmse, t);
  CHECK(r.ok);
  CHECK(rotErr(r.T, T) < 0.3f);
  // mehrdeutig: gleichseitiges Dreieck
  std::vector<Vec3f> e{{0, 0, 0}, {40, 0, 0}, {20, 34.64f, 0}};
  CHECK(!registerMarkers(e, e, 0.5f).ok);
  CHECK(!registerMarkers({{0, 0, 0}, {10, 0, 0}, {25, 0, 0}}, {{0, 0, 0}, {10, 0, 0}, {25, 0, 0}}, 0.5f).ok);
}

TEST(pose_graph_loop) {
  // Kamerafahrt im Kreis mit Drift, Schleifenkanten schließen den Kreis; 10 % grob falsche Schleifen
  for (int n : {200, 2000}) {
    std::vector<Pose> gt(n), est(n);
    for (int i = 0; i < n; i++) {
      const float a = 4 * (float)M_PI * i / n;  // zwei Umläufe
      gt[i] = Pose::Identity();
      gt[i].linear() = (Eigen::AngleAxisf(a, Vec3f::UnitY()) * Eigen::AngleAxisf(0.3f * std::sin(a), Vec3f::UnitX())).toRotationMatrix();
      gt[i].translation() = gt[i].linear() * Vec3f(0, 0, -300) + Vec3f(0, 20 * std::sin(3 * a), 0);
    }
    std::vector<PoseEdge> e;
    est[0] = gt[0];
    for (int i = 0; i + 1 < n; i++) {
      PoseEdge q{i, i + 1, gt[i].inverse() * gt[i + 1] * smallPose(gauss(0.05f), gauss(0.1f)), 1, false};
      e.push_back(q);
      est[i + 1] = est[i] * q.T_ab;
    }
    int outl = 0;
    const int loops = n == 2000 ? 8000 : 600;
    for (int k = 0; k < loops; k++) {
      int a = (int)(rng() % n), b;
      if (k % 2) b = (a + 2 + rng() % 10) % n;
      else b = (a + n / 2 + rng() % 9 - 4) % n;
      if (a == b) continue;
      PoseEdge q{a, b, gt[a].inverse() * gt[b] * smallPose(gauss(0.05f), gauss(0.1f)), 1, true};
      if (k % 10 == 0) { q.T_ab = randPose(100); outl++; }
      e.push_back(q);
    }
    auto err = [&](const std::vector<Pose>& X) { double s = 0; for (int i = 0; i < n; i++) s += (X[i].translation() - gt[i].translation()).norm(); return s / n; };
    const double e0 = err(est);
    const double t = secs([&] { optimizePoseGraph(est, e, 40); });
    printf("  %d Posen, %zu Kanten (%d falsch): Fehler %.2f -> %.3f mm, %.2f s\n", n, e.size(), outl, e0, err(est), t);
    CHECK(err(est) < 0.35);
    CHECK(t < 40);
    CHECK((est[0].matrix() - gt[0].matrix()).norm() < 1e-6f);
  }
}
TEST(pose_graph_random_dense) {
  // zufällig vermascht -> iterativer Löser
  const int n = 2000;
  std::vector<Pose> gt(n), est(n);
  std::vector<PoseEdge> e;
  for (int i = 0; i < n; i++) gt[i] = randPose(300);
  gt[0] = Pose::Identity();
  est = gt;
  for (int i = 1; i < n; i++) est[i] = gt[i] * smallPose(gauss(5), gauss(20));
  for (int k = 0; k < 10000; k++) {
    const int a = k < n - 1 ? k : (int)(rng() % n), b = k < n - 1 ? k + 1 : (int)(rng() % n);
    if (a != b) e.push_back({a, b, gt[a].inverse() * gt[b], 1, k >= n - 1});
  }
  const double t = secs([&] { optimizePoseGraph(est, e, 30); });
  double s = 0;
  for (int i = 0; i < n; i++) s += (est[i].translation() - gt[i].translation()).norm() / n;
  printf("  dicht: Fehler %.4f mm, %.2f s\n", s, t);
  CHECK(s < 0.05);
  CHECK(t < 40);
}
TEST(refine_multi_and_merge) {
  Blob b(50);
  const int n = 8;
  std::vector<PointCloud> c;
  std::vector<Pose> gt, est;
  for (int i = 0; i < n; i++) {
    const float a = 2 * (float)M_PI * i / n;
    const Pose M = i ? randPose(100) : Pose::Identity();
    c.push_back(moved(view(b, Vec3f(std::sin(a), 0.2f, std::cos(a)).normalized(), 40000, 0.05f, true), M));
    c.back().conf.assign(c.back().size(), 0.8f);
    gt.push_back(M.inverse());
    est.push_back(i ? Pose(smallPose(2, 1.5f) * M.inverse()) : gt[0]);
  }
  // fremder Scan ohne Überlappung
  PointCloud far = c[0];
  c.push_back(far);
  Pose off = Pose::Identity();
  off.translation() = Vec3f(1000, 0, 0);
  gt.push_back(off);
  est.push_back(off);
  std::vector<const PointCloud*> pc;
  for (auto& x : c) pc.push_back(&x);
  std::vector<RegResult> r;
  const double t = secs([&] { r = refineMulti(pc, est, 5); });
  double worst = 0;
  for (int i = 0; i < n; i++) { worst = std::max(worst, (double)poseErr(c[i], est[i], gt[i])); CHECK(r[i].ok); }
  CHECK(!r[n].ok);
  printf("  refineMulti: größter Fehler %.4f mm, %.2f s\n", worst, t);
  CHECK(worst < 0.1);
  pc.pop_back();
  est.pop_back();
  PointCloud m;
  const double t2 = secs([&] { m = mergeClouds(pc, est, 0.5f); });
  double s = 0, wrongN = 0;
  for (size_t i = 0; i < m.size(); i++) {
    const Vec3f u = m.P[i].normalized();
    s += std::fabs(m.P[i].norm() - b.r(u));
    wrongN += m.N[i].dot(b.n(u)) < 0.5f;
  }
  printf("  merge: %zu Punkte, mittlere Abweichung %.4f mm, falsche Normalen %.4f, %.2f s\n", m.size(), s / m.size(), wrongN / m.size(), t2);
  CHECK(m.N.size() == m.P.size());
  CHECK(m.conf.size() == m.P.size());
  CHECK(s / m.size() < 0.06);
  CHECK(wrongN / m.size() < 0.002);
  CHECK(m.size() < 320000 / 2);
}
TEST_MAIN()

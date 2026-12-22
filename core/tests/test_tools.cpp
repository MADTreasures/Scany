// Tests: Messen, Druckprüfung, Druckvorbereitung, Aushöhlen.
#include <algorithm>
#include <random>

#include "cad/tools.h"
#include "check.h"
#include "geom/mesh_ops.h"
using namespace scany;

namespace {
constexpr float kPi = 3.14159265f;
// Netz aus belegten Zellen eines ungleichmäßigen Rasters (gemeinsame Eckpunkte, nach außen orientiert)
Mesh cells(const std::vector<float>& X, const std::vector<float>& Y, const std::vector<float>& Z, const std::function<bool(int, int, int)>& on) {
  Mesh m;
  const int nx = (int)X.size(), ny = (int)Y.size(), nz = (int)Z.size();
  std::vector<int> id((size_t)nx * ny * nz, -1);
  auto v = [&](int x, int y, int z) {
    int& i = id[((size_t)z * ny + y) * nx + x];
    if (i < 0) { i = (int)m.V.size(); m.V.push_back(Vec3f(X[x], Y[y], Z[z])); }
    return i;
  };
  auto in = [&](int x, int y, int z) { return x >= 0 && y >= 0 && z >= 0 && x < nx - 1 && y < ny - 1 && z < nz - 1 && on(x, y, z); };
  auto quad = [&](int a, int b, int c, int d) { m.F.push_back(Vec3i(a, b, c)); m.F.push_back(Vec3i(a, c, d)); };
  for (int z = 0; z + 1 < nz; z++) for (int y = 0; y + 1 < ny; y++) for (int x = 0; x + 1 < nx; x++) {
    if (!in(x, y, z)) continue;
    if (!in(x - 1, y, z)) quad(v(x, y, z), v(x, y, z + 1), v(x, y + 1, z + 1), v(x, y + 1, z));
    if (!in(x + 1, y, z)) quad(v(x + 1, y, z), v(x + 1, y + 1, z), v(x + 1, y + 1, z + 1), v(x + 1, y, z + 1));
    if (!in(x, y - 1, z)) quad(v(x, y, z), v(x + 1, y, z), v(x + 1, y, z + 1), v(x, y, z + 1));
    if (!in(x, y + 1, z)) quad(v(x, y + 1, z), v(x, y + 1, z + 1), v(x + 1, y + 1, z + 1), v(x + 1, y + 1, z));
    if (!in(x, y, z - 1)) quad(v(x, y, z), v(x, y + 1, z), v(x + 1, y + 1, z), v(x + 1, y, z));
    if (!in(x, y, z + 1)) quad(v(x, y, z + 1), v(x + 1, y, z + 1), v(x + 1, y + 1, z + 1), v(x, y + 1, z + 1));
  }
  return m;
}
std::vector<float> lin(float a, float b, int n) { std::vector<float> v; for (int i = 0; i <= n; i++) v.push_back(a + (b - a) * i / n); return v; }
Mesh box(Vec3f s, int n) { return cells(lin(0, s.x(), n), lin(0, s.y(), n), lin(0, s.z(), n), [](int, int, int) { return true; }); }
// Tisch: Platte 60x40x4 auf vier Beinen 6x6x30
Mesh table() {
  const std::vector<float> X{0, 6, 20, 40, 54, 60}, Y{0, 6, 20, 34, 40}, Z{0, 10, 20, 30, 34};
  return cells(X, Y, Z, [](int x, int y, int z) { return z == 3 || ((x == 0 || x == 4) && (y == 0 || y == 3)); });
}
Mesh sphere(float r, int n, Vec3f c = Vec3f::Zero()) {
  Mesh m;
  m.V.push_back(c + Vec3f(0, 0, r));
  for (int i = 1; i < n; i++) for (int j = 0; j < 2 * n; j++) {
    const float t = kPi * i / n, f = kPi * j / n;
    m.V.push_back(c + r * Vec3f(std::sin(t) * std::cos(f), std::sin(t) * std::sin(f), std::cos(t)));
  }
  m.V.push_back(c - Vec3f(0, 0, r));
  auto id = [&](int i, int j) { return 1 + (i - 1) * 2 * n + j % (2 * n); };
  for (int j = 0; j < 2 * n; j++) {
    m.F.push_back(Vec3i(0, id(1, j), id(1, j + 1)));
    for (int i = 1; i + 1 < n; i++) { m.F.push_back(Vec3i(id(i, j), id(i + 1, j), id(i + 1, j + 1))); m.F.push_back(Vec3i(id(i, j), id(i + 1, j + 1), id(i, j + 1))); }
    m.F.push_back(Vec3i(id(n - 1, j), (int)m.V.size() - 1, id(n - 1, j + 1)));
  }
  return m;
}
// Zylindermantel (offen), nach außen (oder innen = Bohrung) orientiert, mit Rauschen
Mesh tube(float r, float h, int n, int k, bool inward, float noise) {
  std::mt19937 g(5);
  std::normal_distribution<float> N(0, noise > 0 ? noise : 1);
  Mesh m;
  for (int i = 0; i <= k; i++) for (int j = 0; j < n; j++) {
    const float a = 2 * kPi * j / n, rr = r + (noise > 0 ? N(g) : 0);
    m.V.push_back(Vec3f(rr * std::cos(a), rr * std::sin(a), h * i / k));
  }
  for (int i = 0; i < k; i++) for (int j = 0; j < n; j++) {
    const int a = i * n + j, b = i * n + (j + 1) % n;
    Vec3i f1(a, b, b + n), f2(a, b + n, a + n);
    if (inward) { std::swap(f1[1], f1[2]); std::swap(f2[1], f2[2]); }
    m.F.push_back(f1); m.F.push_back(f2);
  }
  return m;
}
int nearestFace(const Mesh& m, const Vec3f& p) {
  int b = 0; float bd = 1e30f;
  for (size_t i = 0; i < m.F.size(); i++) { const float d = ((m.V[m.F[i][0]] + m.V[m.F[i][1]] + m.V[m.F[i][2]]) / 3.f - p).squaredNorm(); if (d < bd) { bd = d; b = (int)i; } }
  return b;
}
Vec3f center(const Mesh& m, int f) { return (m.V[m.F[f][0]] + m.V[m.F[f][1]] + m.V[m.F[f][2]]) / 3.f; }
bool hint(const PrintCheck& c, const char* s) { for (auto& h : c.hints) if (h.find(s) != std::string::npos) return true; return false; }
Mat3f rot(float deg, Vec3f ax) { return Eigen::AngleAxisf(deg * kPi / 180, ax.normalized()).toRotationMatrix(); }
}  // namespace

TEST(circle) {
  std::mt19937 g(1);
  std::normal_distribution<float> N(0, 0.02f);
  const Mat3f R = rot(37, Vec3f(1, 2, 3));
  std::vector<Vec3f> p;
  for (int i = 0; i < 40; i++) { const float a = 2.f * i / 40; p.push_back(R * Vec3f(12 * std::cos(a) + N(g), 12 * std::sin(a) + N(g), N(g)) + Vec3f(100, 50, -20)); }
  const CircleFit f = fitCircle3d(p);
  CHECK(f.ok);
  CHECK_NEAR(f.r, 12, 0.15);
  CHECK((f.c - Vec3f(100, 50, -20)).norm() < 0.2f);
  CHECK(std::fabs(f.n.dot(R.col(2))) > 0.999f);
  CHECK(f.rms < 0.04f);
  const CircleFit t = fitCircle3d({{1, 0, 0}, {0, 1, 0}, {-1, 0, 0}});
  CHECK(t.ok);
  CHECK_NEAR(t.r, 1, 1e-4);
  CHECK(!fitCircle3d({{0, 0, 0}, {1, 1, 1}, {2, 2, 2}}).ok);
  CHECK(!fitCircle3d({{0, 0, 0}, {1, 1, 1}}).ok);
}
TEST(round_measure) {
  Mesh c = tube(8, 30, 90, 40, false, 0.02f);
  int f = nearestFace(c, Vec3f(8, 0, 15));
  RoundMeasure r = measureRoundAt(c, f, center(c, f));
  printf("  Zylinder: r=%.3f rms=%.3f\n", r.radius, r.rms);
  CHECK(r.kind == 1);
  CHECK_NEAR(r.radius, 8, 0.05);
  CHECK(std::fabs(r.axis.z()) > 0.999f);
  CHECK(!r.concave);
  Mesh b = tube(3, 10, 48, 12, true, 0.f);
  f = nearestFace(b, Vec3f(0, 3, 5));
  r = measureRoundAt(b, f, center(b, f));
  CHECK(r.kind == 1);
  CHECK_NEAR(r.radius, 3, 0.02);
  CHECK(r.concave);
  Mesh s = sphere(20, 40, Vec3f(5, 5, 5));
  f = nearestFace(s, Vec3f(25, 5, 5));
  r = measureRoundAt(s, f, center(s, f));
  printf("  Kugel: Art %d r=%.3f\n", r.kind, r.radius);
  CHECK(r.kind == 2);
  CHECK_NEAR(r.radius, 20, 0.1);
  CHECK((r.c - Vec3f(5, 5, 5)).norm() < 0.2f);
  Mesh q = box(Vec3f(20, 20, 20), 10);
  f = nearestFace(q, Vec3f(10, 10, 20));
  CHECK(measureRoundAt(q, f, center(q, f)).kind == 0);
  f = nearestFace(q, Vec3f(20, 11, 1));
  CHECK(measureRoundAt(q, f, center(q, f)).kind == 0);
}
TEST(thickness_angle) {
  const Mesh q = box(Vec3f(20, 30, 5), 8);
  const int top = nearestFace(q, Vec3f(9, 14, 5)), side = nearestFace(q, Vec3f(20, 14, 2.5f)), bot = nearestFace(q, Vec3f(9, 14, 0));
  CHECK_NEAR(wallThicknessAt(q, top, center(q, top)), 5, 1e-3);
  CHECK_NEAR(wallThicknessAt(q, side, center(q, side)), 20, 1e-3);
  CHECK_NEAR(angleBetweenFaces(q, top, side), 90, 0.5);
  CHECK_NEAR(angleBetweenFaces(q, top, bot), 180, 0.5);
  CHECK_NEAR(angleBetweenFaces(q, top, top), 0, 0.1);
  Mesh open = tube(5, 5, 20, 4, false, 0);
  open.F.resize(2);
  CHECK(wallThicknessAt(open, 0, center(open, 0)) < 0);
}
TEST(geodesic) {
  const Mesh q = box(Vec3f(20, 20, 20), 9);
  // über die Kante: Deckfläche -> Seitenfläche, Abwicklung ergibt exakte Länge
  const int fa = nearestFace(q, Vec3f(3, 4, 20)), fb = nearestFace(q, Vec3f(20, 15, 8));
  const Vec3f a = center(q, fa), b = center(q, fb);
  std::vector<Vec3f> path;
  const float d = geodesicDistance(q, a, fa, b, fb, &path);
  const float exact = std::hypot((20 - a.x()) + (20 - b.z()), b.y() - a.y());
  printf("  Quader: %.4f, exakt %.4f, %zu Punkte\n", d, exact, path.size());
  CHECK_NEAR(d, exact, 0.01 * exact);
  CHECK(path.size() >= 3 && (path.front() - a).norm() < 1e-5f && (path.back() - b).norm() < 1e-5f);
  const Mesh s = sphere(30, 80);
  const int f1 = nearestFace(s, 30 * Vec3f(0.3f, 0.1f, 0.9f).normalized()), f2 = nearestFace(s, 30 * Vec3f(-0.7f, 0.5f, -0.2f).normalized());
  const Vec3f u = center(s, f1), v = center(s, f2);
  const float g = geodesicDistance(s, u, f1, v, f2, nullptr), ge = 30 * std::acos(u.normalized().dot(v.normalized()));
  printf("  Kugel: %.3f, exakt %.3f\n", g, ge);
  CHECK_NEAR(g, ge, 0.01 * ge);
  Mesh two = q;
  append(two, sphere(3, 8, Vec3f(100, 0, 0)));
  CHECK(geodesicDistance(two, a, fa, center(two, (int)two.F.size() - 1), (int)two.F.size() - 1, nullptr) < 0);
}
TEST(section) {
  const Mesh t = table();
  auto c = sectionContours(t, Vec3f(0, 0, 1), -15);
  CHECK(c.size() == 4);
  for (auto& l : c) {
    CHECK((l.front() - l.back()).norm() < 1e-6f);
    float len = 0;
    for (size_t i = 0; i + 1 < l.size(); i++) len += (l[i + 1] - l[i]).norm();
    CHECK_NEAR(len, 24, 1e-3);
  }
  CHECK(sectionContours(t, Vec3f(0, 0, 2), -64).size() == 1);   // z = 32
  CHECK(sectionContours(t, Vec3f(0, 0, 1), -100).empty());
  c = sectionContours(t, Vec3f(0, 0, 1), -10);  // genau durch Eckpunkte
  CHECK(c.size() == 4);
  const Mesh o = tube(5, 10, 32, 5, false, 0);
  c = sectionContours(o, Vec3f(1, 0, 0), 0);  // offener Mantel längs -> zwei offene Linien
  CHECK(c.size() == 2);
}
TEST(dev_stats) {
  std::vector<float> d{0.1f, -0.1f, 0.3f, NAN, 5.f, -0.2f};
  const DeviationStats s = deviationStats(d, 10, 1.f);
  CHECK(s.count == 5);
  CHECK_NEAR(s.mean, 5.1 / 5, 1e-5);
  CHECK_NEAR(s.maxPos, 5, 1e-6);
  CHECK_NEAR(s.maxNeg, -0.2, 1e-6);
  int sum = 0;
  for (int h : s.histogram) sum += h;
  CHECK(sum == 5 && s.histogram.size() == 10 && s.histogram.back() == 1);
  CHECK(deviationStats({}, 5, 1).count == 0);
}
TEST(print_check) {
  const Mesh t = table();
  PrintCheck c = checkPrint(t, 45, 1.2f, 1.24f);
  CHECK(c.closed);
  CHECK(c.components == 1);
  CHECK_NEAR(c.volume, 60 * 40 * 4 + 4 * 36 * 30, 1);
  CHECK_NEAR(c.contactArea, 4 * 36, 0.1);
  CHECK_NEAR(c.overhangArea, 60 * 40 - 4 * 36, 1);
  CHECK_NEAR(c.minThickness, 4, 0.05);
  CHECK_NEAR(c.weightGrams, c.volume / 1000 * 1.24, 1e-3);
  CHECK(hint(c, "Überhänge"));
  c = checkPrint(t, 45, 5, 1.24f);
  CHECK(c.thinFraction > 0.3);
  CHECK(hint(c, "dünner als 5,0 mm"));
  Mesh o = t;
  std::vector<uint8_t> del(o.F.size(), 0);
  del[0] = 1;
  del[nearestFace(o, Vec3f(30, 20, 34))] = 1;
  removeFaces(o, del);
  c = checkPrint(o, 45, 1.2f, 1.24f);
  CHECK(!c.closed && c.holes == 2);
  CHECK(hint(c, "Das Netz hat 2 Löcher und ist nicht wasserdicht."));
  for (auto& h : c.hints) printf("  Hinweis: %s\n", h.c_str());
  const PrintCheck k = checkPrint(box(Vec3f(20, 20, 20), 4), 45, 1, 1);
  CHECK(hint(k, "druckbereit"));
}
TEST(orientation_and_prepare) {
  Mesh t = table();
  const Mat3f R = rot(63, Vec3f(1, -2, 0.7f));
  Eigen::Affine3f A = Eigen::Affine3f::Identity();
  A.linear() = R;
  A.translation() = Vec3f(30, -80, 12);
  transform(t, A);
  const auto o = suggestOrientations(t, 45, 5);
  CHECK(o.size() == 5);
  for (auto& x : o) printf("  Lage: Überhang %.0f, Auflage %.0f, Höhe %.1f, Güte %.1f\n", x.overhangArea, x.contactArea, x.height, x.score);
  CHECK(o[0].overhangArea < 5);         // Platte nach unten
  CHECK_NEAR(o[0].contactArea, 2400, 10);
  Mesh p = t;
  std::vector<uint8_t> del(p.F.size(), 0);
  del[3] = 1;
  removeFaces(p, del);
  const Mesh before = p;
  const Eigen::Affine3f T = preparePrint(p, {});
  const BBox b = bboxOf(p.V);
  CHECK_NEAR(b.lo.z(), 0, 1e-3);
  CHECK_NEAR(b.center().x(), 0, 1e-3);
  CHECK_NEAR(b.size().z(), 34, 0.05);
  CHECK(meshStats(p).closed);
  CHECK(meshVolume(p) > 0);
  // Transformation bildet alte auf neue Koordinaten ab: transformierte alte Punkte liegen auf dem neuen Netz
  const MeshIndex mi(p);
  double worst = 0;
  for (auto& v : before.V) worst = std::max(worst, (double)mi.closest(T * v).dist);
  CHECK(worst < 1e-2);
  // Kugel: ebene Grundfläche wird geschnitten
  Mesh s = sphere(20, 40);
  PrintPrepOptions po;
  po.flatBaseCut = 0.5f;
  preparePrint(s, po);
  const PrintCheck c = checkPrint(s, 45, 1, 1);
  printf("  Kugel: Auflage %.1f mm², Höhe %.2f\n", c.contactArea, c.size.z());
  CHECK(c.closed);
  CHECK_NEAR(c.size.z(), 39.5, 0.05);
  CHECK(c.contactArea > 45);
}
TEST(hollow_shapes) {
  Mesh b = box(Vec3f(40, 30, 25), 6);
  for (size_t i = 0; i < b.V.size(); i++) b.C.push_back({200, 100, 50, 255});
  const Mesh orig = b;
  auto t0 = std::chrono::steady_clock::now();
  hollow(b, 2, 0);
  printf("  Quader: %zu Dreiecke, %.2f s\n", b.F.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  const MeshStats s = meshStats(b);
  CHECK(s.closed);
  CHECK(s.components == 2);
  CHECK_NEAR(s.volume, 40 * 30 * 25 - 36 * 26 * 21, 0.03 * 36 * 26 * 21);
  CHECK(b.C.size() == b.V.size());
  CHECK(b.C.back()[0] == 200);
  const PrintCheck c = checkPrint(b, 45, 1.8f, 1);
  printf("  Wand gemessen: %.3f mm\n", c.minThickness);
  CHECK_NEAR(c.minThickness, 2, 0.1);
  Mesh k = sphere(25, 60);
  t0 = std::chrono::steady_clock::now();
  hollow(k, 1.5f, 4);
  const MeshStats q = meshStats(k);
  printf("  Kugel mit Ablaufloch: %zu Dreiecke, %.2f s, Volumen %.0f\n", k.F.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), q.volume);
  CHECK(q.closed);
  CHECK(q.components == 1);  // durch das Loch verbunden
  CHECK_NEAR(q.volume, 4.0 / 3 * M_PI * (25 * 25 * 25 - 23.5 * 23.5 * 23.5), 400);
  const auto cut = sectionContours(k, Vec3f(0, 0, 1), 24.2f);
  CHECK(cut.size() == 2);
  if (cut.size() == 2) {
    const CircleFit f = fitCircle3d(cut[0].size() && fitCircle3d(cut[0]).r < fitCircle3d(cut[1]).r ? cut[0] : cut[1]);
    CHECK_NEAR(f.r, 2, 0.05);
  }
  bool thrown = false;
  Mesh z = box(Vec3f(10, 10, 10), 3);
  try { hollow(z, 6, 0); } catch (const Error&) { thrown = true; }
  CHECK(thrown);
  CHECK(z.F.size() == box(Vec3f(10, 10, 10), 3).F.size());
  thrown = false;
  z.F.pop_back();
  try { hollow(z, 1, 0); } catch (const Error& e) { thrown = true; printf("  Meldung: %s\n", e.what()); }
  CHECK(thrown);
  // Textur-Koordinaten bleiben erhalten
  Mesh u = box(Vec3f(30, 30, 30), 5);
  u.texture = std::make_shared<ImageU8>(8, 8, 3, 90);
  for (auto& f : u.F) for (int i = 0; i < 3; i++) u.UV.push_back(Vec2f(u.V[f[i]].x() / 30, u.V[f[i]].y() / 30));
  hollow(u, 2, 5);
  CHECK(u.UV.size() == 3 * u.F.size() && u.texture);
  double worst = 0;
  for (size_t f = 0; f < u.F.size(); f++) {
    if (center(u, (int)f).z() < 29.99f) continue;
    for (int i = 0; i < 3; i++) worst = std::max(worst, (double)(u.UV[3 * f + i] - Vec2f(u.V[u.F[f][i]].x() / 30, u.V[u.F[f][i]].y() / 30)).norm());
  }
  CHECK(worst < 1e-3);
}
TEST_MAIN()

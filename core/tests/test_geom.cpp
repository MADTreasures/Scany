#include "check.h"
#include <algorithm>
#include <limits>
#include <random>
#include <set>
#include "geom/mesh_ops.h"
using namespace scany;
namespace {
// ---- Testkörper ----
Mesh sphere(float r, int nu, int nv, bool cap = true, float vMax = 1) {  // UV-Kugel; vMax<1 lässt unten ein Loch
  Mesh m;
  m.V.push_back(Vec3f(0, 0, r));
  int rows = (int)(nv * vMax) - 1;
  for (int j = 1; j <= rows; j++) for (int i = 0; i < nu; i++) {
    float t = (float)M_PI * j / nv, p = 2 * (float)M_PI * i / nu;
    m.V.push_back(r * Vec3f(std::sin(t) * std::cos(p), std::sin(t) * std::sin(p), std::cos(t)));
  }
  auto id = [&](int j, int i) { return 1 + (j - 1) * nu + i % nu; };
  for (int i = 0; i < nu; i++) m.F.push_back(Vec3i(0, id(1, i), id(1, i + 1)));
  for (int j = 1; j < rows; j++) for (int i = 0; i < nu; i++) {
    m.F.push_back(Vec3i(id(j, i), id(j + 1, i), id(j + 1, i + 1)));
    m.F.push_back(Vec3i(id(j, i), id(j + 1, i + 1), id(j, i + 1)));
  }
  if (cap && vMax >= 1) {
    int s = (int)m.V.size();
    m.V.push_back(Vec3f(0, 0, -r));
    for (int i = 0; i < nu; i++) m.F.push_back(Vec3i(s, id(rows, i + 1), id(rows, i)));
  }
  return m;
}
Mesh box(const Vec3f& lo, const Vec3f& hi, int n = 1) {  // n x n Unterteilung je Seite, verschweißt
  Mesh m;
  for (int ax = 0; ax < 3; ax++) for (int s = 0; s < 2; s++) {
    int u = (ax + 1) % 3, v = (ax + 2) % 3, b = (int)m.V.size();
    for (int j = 0; j <= n; j++) for (int i = 0; i <= n; i++) {
      Vec3f p;
      p[ax] = s ? hi[ax] : lo[ax];
      p[u] = lo[u] + (hi[u] - lo[u]) * i / n;
      p[v] = lo[v] + (hi[v] - lo[v]) * j / n;
      m.V.push_back(p);
    }
    for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) {
      int a = b + j * (n + 1) + i, c = a + n + 1;
      if (s) { m.F.push_back(Vec3i(a, a + 1, c + 1)); m.F.push_back(Vec3i(a, c + 1, c)); }
      else { m.F.push_back(Vec3i(a, c + 1, a + 1)); m.F.push_back(Vec3i(a, c, c + 1)); }
    }
  }
  weldVertices(m, 1e-4f);
  return m;
}
Mesh torus(float R, float r, int n, int k) {
  Mesh m;
  for (int i = 0; i < n; i++) for (int j = 0; j < k; j++) {
    float a = 2 * (float)M_PI * i / n, b = 2 * (float)M_PI * j / k;
    m.V.push_back(Vec3f((R + r * std::cos(b)) * std::cos(a), (R + r * std::cos(b)) * std::sin(a), r * std::sin(b)));
  }
  auto id = [&](int i, int j) { return (i % n) * k + j % k; };
  for (int i = 0; i < n; i++) for (int j = 0; j < k; j++) {
    m.F.push_back(Vec3i(id(i, j), id(i + 1, j), id(i + 1, j + 1)));
    m.F.push_back(Vec3i(id(i, j), id(i + 1, j + 1), id(i, j + 1)));
  }
  return m;
}
Mesh cylinder(float r, float h, int n, int k) {  // oben und unten offen
  Mesh m;
  for (int j = 0; j <= k; j++) for (int i = 0; i < n; i++) {
    float a = 2 * (float)M_PI * i / n;
    m.V.push_back(Vec3f(r * std::cos(a), r * std::sin(a), h * j / k));
  }
  for (int j = 0; j < k; j++) for (int i = 0; i < n; i++) {
    int a = j * n + i, b = j * n + (i + 1) % n;
    m.F.push_back(Vec3i(a, b, b + n));
    m.F.push_back(Vec3i(a, b + n, a + n));
  }
  return m;
}
void colorByPos(Mesh& m) {
  BBox b = bboxOf(m.V);
  m.C.clear();
  for (auto& v : m.V) {
    Vec3f t = (v - b.lo).cwiseQuotient(b.size().cwiseMax(1e-6f)) * 255;
    m.C.push_back({(uint8_t)t.x(), (uint8_t)t.y(), (uint8_t)t.z(), 255});
  }
}
// strenge Prüfung: orientierte Kanten höchstens einmal, je Punkt genau ein Fächer
bool manifoldOk(const Mesh& m, bool closed) {
  std::vector<std::pair<int, int>> e;
  std::vector<int> deg(m.V.size(), 0);
  for (auto& t : m.F) for (int i = 0; i < 3; i++) {
    if (t[i] < 0 || t[i] >= (int)m.V.size() || t[i] == t[(i + 1) % 3]) return false;
    e.push_back({t[i], t[(i + 1) % 3]});
    deg[t[i]]++;
  }
  std::sort(e.begin(), e.end());
  for (size_t i = 1; i < e.size(); i++) if (e[i] == e[i - 1]) return false;
  auto has = [&](int a, int b) { return std::binary_search(e.begin(), e.end(), std::make_pair(a, b)); };
  if (closed) for (auto& x : e) if (!has(x.second, x.first)) return false;
  // Fächer: Ecken je Punkt über gemeinsame Kanten verbinden
  std::vector<std::vector<std::pair<int, int>>> fan(m.V.size());
  for (auto& t : m.F) for (int i = 0; i < 3; i++) fan[t[i]].push_back({t[(i + 1) % 3], t[(i + 2) % 3]});
  for (auto& f : fan) {
    if (f.empty()) return false;  // unbenutzte Punkte sind nach jeder Operation unerwünscht
    std::vector<uint8_t> s(f.size(), 0);
    std::vector<size_t> q{0};
    s[0] = 1;
    for (size_t h = 0; h < q.size(); h++) for (size_t j = 0; j < f.size(); j++)
      if (!s[j] && (f[q[h]].second == f[j].first || f[q[h]].first == f[j].second)) { s[j] = 1; q.push_back(j); }
    if (q.size() != f.size()) return false;
  }
  return true;
}
std::mt19937 rng(7);
float gauss() { static std::normal_distribution<float> d; return d(rng); }
}  // namespace

TEST(basics) {
  Mesh c = box(Vec3f(0, 0, 0), Vec3f(10, 20, 30));
  CHECK(c.V.size() == 8 && c.F.size() == 12);
  CHECK(manifoldOk(c, true));
  CHECK_NEAR(meshVolume(c), 6000, 1e-2);
  CHECK_NEAR(meshArea(c), 2 * (200 + 300 + 600), 1e-2);
  computeNormals(c);
  CHECK_NEAR(c.N[0].norm(), 1, 1e-5);
  Eigen::Affine3f T = Eigen::Affine3f::Identity();
  T.linear() = Eigen::Vector3f(-1, 1, 1).asDiagonal();  // Spiegelung
  Mesh q = c;
  transform(q, T);
  CHECK_NEAR(meshVolume(q), 6000, 1e-2);
  Mesh r = q;
  computeNormals(r);
  for (size_t i = 0; i < r.N.size(); i++) CHECK(r.N[i].dot(q.N[i]) > 0.8f);
  auto s = meshStats(c);
  CHECK(s.closed && s.components == 1 && s.boundaryEdges == 0 && s.nonManifoldEdges == 0);
  Mesh two = c;
  T = Eigen::Affine3f(Eigen::Translation3f(100, 0, 0));
  Mesh d = c;
  transform(d, T);
  colorByPos(d);
  append(two, d);
  CHECK(two.C.size() == two.V.size() && two.N.size() == two.V.size());
  CHECK(meshStats(two).components == 2);
  CHECK(removeSmallComponents(two, 0, true) == 1);
  CHECK(two.F.size() == 12);
}
TEST(empty_and_nan) {
  Mesh e;
  repairMesh(e); smoothTaubin(e, 3); smoothBilateral(e, 3, 0.5f); sharpenMesh(e, 1); decimate(e, 10); subdivide(e); cutPlane(e, Vec3f(0, 0, 1), 0, true);
  remeshIsotropic(e, 1, 2); computeNormals(e); compact(e);
  CHECK(removeSpikes(e, 0.5f) == 0 && fillHoles(e, 0, HoleFill::Smooth) == 0 && findHoles(e).empty() && weldVertices(e, 1) == 0);
  CHECK(!meshStats(e).closed);
  CHECK(MeshIndex(e).raycast(Vec3f(0, 0, 0), Vec3f(0, 0, 1)).face < 0);
  CHECK(PointIndex({}).nearest(Vec3f(0, 0, 0)) < 0);
  PointCloud pc;
  removeOutliers(pc, 8, 1); removeIsolatedClusters(pc, 1, 0.1f); voxelDownsample(pc, 1); estimateNormals(pc, 8); smoothMls(pc, 1);
  bool thrown = false;
  try { poissonMesh(pc, {}); } catch (const Error&) { thrown = true; }
  CHECK(thrown);
  Mesh m = box(Vec3f(0, 0, 0), Vec3f(1, 1, 1), 4);
  m.V[5].x() = std::numeric_limits<float>::quiet_NaN();
  m.F.push_back(Vec3i(0, 1, 99999));
  repairMesh(m);
  CHECK(manifoldOk(m, false) && meshStats(m).boundaryLoops == 1);
  CHECK(fillHoles(m, 0, HoleFill::Flat) == 1);
  CHECK(manifoldOk(m, true));
}
TEST(weld) {
  Mesh s = sphere(10, 60, 30), soup;
  for (auto& t : s.F) for (int i = 0; i < 3; i++) { soup.V.push_back(s.V[t[i]] + 1e-4f * Vec3f(gauss(), gauss(), gauss())); }
  for (int i = 0; i < (int)s.F.size(); i++) soup.F.push_back(Vec3i(3 * i, 3 * i + 1, 3 * i + 2));
  weldVertices(soup, 5e-3f);
  CHECK(soup.V.size() == s.V.size());
  CHECK(manifoldOk(soup, true));
}
TEST(repair_nonmanifold) {
  // zwei Würfel, die sich eine Kante teilen (4 Dreiecke an der Kante) + ein weiterer mit gemeinsamer Ecke
  Mesh m = box(Vec3f(0, 0, 0), Vec3f(1, 1, 1), 2);
  append(m, box(Vec3f(1, 1, 0), Vec3f(2, 2, 1), 2));
  append(m, box(Vec3f(2, 2, 1), Vec3f(3, 3, 2), 2));
  weldVertices(m, 1e-5f);
  CHECK(meshStats(m).nonManifoldEdges == 2);
  m.F.push_back(m.F[3]);                                  // Dublette
  m.F.push_back(Vec3i(m.F[5][0], m.F[5][2], m.F[5][1]));  // Dublette umgekehrt
  m.F.push_back(Vec3i(1, 1, 2));                          // entartet
  for (size_t f = 0; f < m.F.size(); f += 3) std::swap(m.F[f][1], m.F[f][2]);  // Orientierung zerstören
  repairMesh(m);
  CHECK(manifoldOk(m, true));
  auto s = meshStats(m);
  CHECK(s.closed && s.components == 3);
  CHECK_NEAR(s.volume, 3, 1e-4);
}
TEST(repair_wall_fin_moebius) {
  // Innenwand quer durch eine Kiste (3 Dreiecke je Kante)
  Mesh a = box(Vec3f(0, 0, 0), Vec3f(1, 1, 1), 1), b = box(Vec3f(1, 0, 0), Vec3f(2, 1, 1), 1);
  append(a, b);
  weldVertices(a, 1e-5f);
  repairMesh(a);
  CHECK(manifoldOk(a, false));
  CHECK_NEAR(std::fabs(meshVolume(a)), 2, 0.4);
  // Möbiusband: nicht orientierbar -> wird aufgetrennt
  Mesh mb;
  int n = 40, w = 4;
  for (int i = 0; i < n; i++) for (int j = 0; j <= w; j++) {
    float t = 2 * (float)M_PI * i / n, s = (j - w / 2.f) * 0.3f;
    mb.V.push_back(Vec3f((5 + s * std::cos(t / 2)) * std::cos(t), (5 + s * std::cos(t / 2)) * std::sin(t), s * std::sin(t / 2)));
  }
  auto id = [&](int i, int j) { return i < n ? i * (w + 1) + j : w - j; };
  for (int i = 0; i < n; i++) for (int j = 0; j < w; j++) {
    mb.F.push_back(Vec3i(id(i, j), id(i + 1, j), id(i + 1, j + 1)));
    mb.F.push_back(Vec3i(id(i, j), id(i + 1, j + 1), id(i, j + 1)));
  }
  repairMesh(mb);
  CHECK(manifoldOk(mb, false));
  CHECK(mb.F.size() >= (size_t)(2 * n * w - 8));
  // zufällige Dreieckssuppe über wenigen Punkten: schlimmster Fall
  for (int k = 0; k < 20; k++) {
    Mesh r;
    for (int i = 0; i < 30; i++) r.V.push_back(Vec3f(gauss(), gauss(), gauss()));
    for (int i = 0; i < 400; i++) r.F.push_back(Vec3i(rng() % 30, rng() % 30, rng() % 30));
    repairMesh(r);
    CHECK(manifoldOk(r, false));
    fillHoles(r, 0, HoleFill::Smooth);
    CHECK(manifoldOk(r, true));
  }
  Mesh fl = sphere(5, 20, 10);
  for (auto& t : fl.F) std::swap(t[0], t[1]);
  repairMesh(fl);
  CHECK(meshVolume(fl) > 0);
  // Hohlkörper: innere Schale bleibt nach innen orientiert
  Mesh in = sphere(3, 20, 10), out = sphere(5, 20, 10);
  double hollow = meshVolume(out) - meshVolume(in);
  for (auto& t : in.F) std::swap(t[0], t[1]);
  append(out, in);
  repairMesh(out);
  CHECK_NEAR(meshVolume(out), hollow, 1e-2);
}
TEST(holes_sphere_smooth) {
  Mesh m = sphere(20, 120, 60, false, 0.7f);  // fehlende Kappe ab 126°
  colorByPos(m);
  computeNormals(m);
  auto h = findHoles(m);
  CHECK(h.size() == 1 && h[0].loop.size() == 120);
  CHECK_NEAR(h[0].normal.z(), -1, 1e-3);
  size_t old = m.V.size();
  Mesh flat = m;
  fillHole(m, h[0], HoleFill::Smooth);
  CHECK(manifoldOk(m, true));
  CHECK(m.C.size() == m.V.size() && m.N.size() == m.V.size());
  float worst = 0;
  for (size_t v = old; v < m.V.size(); v++) worst = std::max(worst, std::fabs(m.V[v].norm() - 20));
  printf("  Kappe: %zu neue Punkte, max. Abweichung von der Kugel %.2f mm\n", m.V.size() - old, worst);
  CHECK(worst < 2.5f);
  fillHole(flat, h[0], HoleFill::Flat);
  CHECK(manifoldOk(flat, true));
  for (size_t v = old; v < flat.V.size(); v++) CHECK_NEAR(flat.V[v].z(), flat.V[h[0].loop[0]].z(), 1e-3);
  bool thrown = false;
  try { fillHole(flat, h[0], HoleFill::Flat); } catch (const Error&) { thrown = true; }
  CHECK(thrown);  // bereits geschlossen
}
TEST(holes_many) {
  Mesh m = torus(30, 10, 400, 150);
  std::vector<uint8_t> del(m.F.size(), 0);
  for (int k = 0; k < 150; k++) {
    Vec3f c = m.V[rng() % m.V.size()];
    float r = 0.3f + 0.02f * (rng() % 100);
    for (size_t f = 0; f < m.F.size(); f++) if ((m.V[m.F[f][0]] - c).norm() < r) del[f] = 1;
  }
  for (int k = 0; k < 500; k++) del[rng() % del.size()] = 1;
  removeFaces(m, del);
  Mesh f = m;
  int n = fillHoles(m, 0, HoleFill::Smooth);
  CHECK(n > 100);
  CHECK(manifoldOk(m, true));
  CHECK_NEAR(meshVolume(m), 2 * M_PI * M_PI * 30 * 100, 700);
  fillHoles(f, 0, HoleFill::Flat);
  CHECK(manifoldOk(f, true));
}
TEST(holes_shapes) {
  for (HoleFill mode : {HoleFill::Flat, HoleFill::Smooth}) {
    Mesh c = cylinder(10, 30, 700, 40);  // große ebene Schleifen (> Liepa-Grenze)
    CHECK(fillHoles(c, 0, mode) == 2);
    CHECK(manifoldOk(c, true));
    if (mode == HoleFill::Flat) CHECK_NEAR(meshVolume(c), M_PI * 100 * 30, 5);
    Mesh w = cylinder(10, 30, 1500, 30);  // stark gewellter Rand, nicht als Polygon projizierbar
    for (size_t v = 0; v < w.V.size(); v++) if (w.V[v].z() > 29.9f) {
      float a = std::atan2(w.V[v].y(), w.V[v].x());
      w.V[v].z() += 6 * std::sin(5 * a);
      float k = 1 + 0.5f * std::cos(5 * a);
      w.V[v].x() *= k; w.V[v].y() *= k;
    }
    CHECK(fillHoles(w, 0, mode) == 2);
    CHECK(manifoldOk(w, true));
    // winzige Löcher: Dreieck, Viereck, einzelnes Dreieck als ganzes Netz
    Mesh s = sphere(5, 16, 8);
    std::vector<uint8_t> del(s.F.size(), 0);
    del[40] = 1; del[80] = del[81] = 1;
    removeFaces(s, del);
    CHECK(fillHoles(s, 0, mode) == 2);
    CHECK(manifoldOk(s, true));
    Mesh t;
    t.V = {Vec3f(0, 0, 0), Vec3f(1, 0, 0), Vec3f(0, 1, 0)};
    t.F = {Vec3i(0, 1, 2)};
    fillHoles(t, 0, mode);
    CHECK(manifoldOk(t, true) && t.F.size() == 4);  // nicht zwei deckungsgleiche Dreiecke
    Mesh q;  // Würfel ohne Deckel: Diagonale darf keine vorhandene Kante treffen
    q = box(Vec3f(0, 0, 0), Vec3f(1, 1, 1));
    std::vector<uint8_t> d2(q.F.size(), 0);
    d2[0] = d2[1] = 1;
    removeFaces(q, d2);
    CHECK(fillHoles(q, 0, mode) == 1);
    CHECK(manifoldOk(q, true));
  }
}
TEST(taubin) {
  Mesh m = sphere(50, 200, 100);
  for (auto& v : m.V) v += v.normalized() * 0.15f * gauss();
  auto rms = [](const Mesh& q) { double s = 0; for (auto& v : q.V) s += std::pow(v.norm() - 50, 2); return std::sqrt(s / q.V.size()); };
  double r0 = rms(m), v0 = meshVolume(m);
  smoothTaubin(m, 20);
  CHECK(rms(m) < 0.5 * r0);
  CHECK_NEAR(meshVolume(m) / v0, 1, 0.01);
  Mesh c = cylinder(10, 20, 100, 20);
  for (auto& v : c.V) if (v.z() < 0.1f || v.z() > 19.9f) v.z() += 0.1f * gauss();
  smoothTaubin(c, 30);
  for (auto& h : findHoles(c)) CHECK_NEAR(h.perimeter, 2 * M_PI * 10, 0.4);
  std::vector<uint8_t> mask(m.V.size(), 0);
  Mesh k = m;
  smoothTaubin(k, 5, 0.5f, -0.53f, &mask);
  CHECK(k.V == m.V);
}
TEST(bilateral_cube) {
  Mesh m = box(Vec3f(0, 0, 0), Vec3f(40, 40, 40), 40), ref = m;
  for (auto& v : m.V) v += 0.15f * Vec3f(gauss(), gauss(), gauss());
  auto err = [&](const Mesh& q) {
    MeshIndex idx(ref);
    double s = 0;
    for (auto& v : q.V) s += std::pow(idx.closest(v).dist, 2);
    return std::sqrt(s / q.V.size());
  };
  auto roughness = [](const Mesh& q) {  // Winkel zur nächsten Achse
    double s = 0, a = 0;
    for (size_t f = 0; f < q.F.size(); f++) {
      auto& t = q.F[f];
      double w = (q.V[t[1]] - q.V[t[0]]).cross(q.V[t[2]] - q.V[t[0]]).norm();
      s += w * std::acos(std::min(1.f, faceNormal(q, (int)f).cwiseAbs().maxCoeff()));
      a += w;
    }
    return s / a * 180 / M_PI;
  };
  double e0 = err(m), r0 = roughness(m);
  Mesh t = m;
  smoothBilateral(m, 10, 0.5f);
  double corner = 1e9;
  for (auto& v : m.V) corner = std::min(corner, (double)v.norm());
  printf("  Abweichung %.3f -> %.3f mm, Rauheit %.1f -> %.1f Grad, Ecke %.2f mm\n", e0, err(m), r0, roughness(m), corner);
  CHECK(roughness(m) < 2.5);
  CHECK(err(m) < e0);
  CHECK(corner < 0.6);
  CHECK_NEAR(meshVolume(m), 64000, 300);
}
TEST(spikes_sharpen) {
  Mesh m = sphere(20, 100, 50);
  Mesh ref = m;
  std::vector<int> id{777, 1500, 2345, 3333};
  for (int i : id) m.V[i] *= 1.3f;
  int n = removeSpikes(m, 0.5f);
  printf("  %d Stacheln entfernt\n", n);
  CHECK(n >= 4 && n < 20);
  for (int i : id) CHECK_NEAR(m.V[i].norm(), 20, 0.3);
  Mesh s = ref;
  CHECK(removeSpikes(s, 0.5f) == 0);
  for (auto& v : s.V) v *= 1 + 0.01f * std::sin(v.x() * 2);
  auto amp = [](const Mesh& q) { double a = 0; for (auto& v : q.V) a += std::fabs(v.norm() - 20); return a / q.V.size(); };
  double a0 = amp(s);
  sharpenMesh(s, 1);
  CHECK(amp(s) > 1.05 * a0);
}
TEST(decimate_quality) {
  Mesh m = box(Vec3f(0, 0, 0), Vec3f(10, 10, 10), 30);
  colorByPos(m);
  m.tag.assign(m.F.size(), 0);
  for (size_t f = 0; f < m.F.size(); f++) { int a; faceNormal(m, (int)f).cwiseAbs().maxCoeff(&a); m.tag[f] = a; }
  Mesh n = m;
  decimate(n, 12);
  printf("  Würfel: %zu Dreiecke\n", n.F.size());
  CHECK(n.F.size() <= 14 && manifoldOk(n, true));
  CHECK_NEAR(meshVolume(n), 1000, 1);
  for (size_t f = 0; f < n.F.size(); f++) { int a; faceNormal(n, (int)f).cwiseAbs().maxCoeff(&a); CHECK(n.tag[f] == a); }
  Mesh s = sphere(20, 300, 150);
  colorByPos(s);
  Mesh ref = s;
  decimate(s, 3000);
  CHECK(s.F.size() <= 3000 && s.F.size() > 2900 && manifoldOk(s, true));
  CHECK(s.C.size() == s.V.size());
  auto d = deviation(s, ref, 5);
  float w = 0;
  for (float x : d) w = std::max(w, std::fabs(x));
  CHECK(w < 0.15f);
  for (size_t v = 0; v < s.V.size(); v += 50) CHECK_NEAR(s.C[v][2], (s.V[v].z() + 20) / 40 * 255, 12);
  Mesh e = ref;
  decimate(e, 0, 0.02f);
  printf("  Kugel mit 0,02 mm Toleranz: %zu -> %zu Dreiecke\n", ref.F.size(), e.F.size());
  CHECK(e.F.size() < ref.F.size() / 3 && manifoldOk(e, true));
  Mesh c = cylinder(10, 20, 200, 40);  // Rand bleibt erhalten
  decimate(c, 1000);
  CHECK(manifoldOk(c, false));
  auto h = findHoles(c);
  CHECK(h.size() == 2);
  for (auto& x : h) CHECK_NEAR(x.perimeter, 2 * M_PI * 10, 0.5);
  Mesh t = sphere(1, 8, 4);
  decimate(t, 4);
  CHECK(manifoldOk(t, true) && t.F.size() >= 4);
}
TEST(decimate_speed) {
  Mesh m = torus(60, 20, 1000, 500);
  for (auto& v : m.V) v += 0.01f * Vec3f(gauss(), gauss(), gauss());
  auto t0 = std::chrono::steady_clock::now();
  decimate(m, 200000);
  printf("  1M -> %zu Dreiecke in %.2f s\n", m.F.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  CHECK(m.F.size() <= 200000 && m.F.size() > 199000);
  CHECK(manifoldOk(m, true));
  CHECK_NEAR(meshVolume(m) / (2 * M_PI * M_PI * 60 * 400), 1, 0.002);
  bool c = false;
  try { decimate(m, 1000, 0, [](float f, const char*) { return f < 0.3f; }); } catch (const Cancelled&) { c = true; }
  CHECK(c);
}
TEST(remesh_subdivide) {
  Mesh m = box(Vec3f(0, 0, 0), Vec3f(20, 20, 20), 2);
  remeshIsotropic(m, 1.5f, 6);
  CHECK(manifoldOk(m, true));
  CHECK_NEAR(meshVolume(m), 8000, 20);
  double lo = 1e9, hi = 0, avg = 0;
  for (auto& t : m.F) for (int i = 0; i < 3; i++) { double l = (m.V[t[i]] - m.V[t[(i + 1) % 3]]).norm(); lo = std::min(lo, l); hi = std::max(hi, l); avg += l; }
  avg /= 3.0 * m.F.size();
  printf("  Kantenlänge min %.2f mittel %.2f max %.2f\n", lo, avg, hi);
  CHECK_NEAR(avg, 1.5, 0.3);
  CHECK(hi < 2.6);
  Mesh s = sphere(20, 60, 30);
  remeshIsotropic(s, 1, 5);
  CHECK(manifoldOk(s, true));
  CHECK_NEAR(meshVolume(s), 4.0 / 3 * M_PI * 8000, 400);
  Mesh c = cylinder(10, 20, 64, 5);
  remeshIsotropic(c, 0.8f, 4);
  CHECK(manifoldOk(c, false) && findHoles(c).size() == 2);
  Mesh u = sphere(10, 40, 20);
  colorByPos(u);
  u.UV.assign(u.F.size() * 3, Vec2f(0.5f, 0.5f));
  u.tag.assign(u.F.size(), 3);
  size_t n = u.F.size();
  subdivide(u);
  CHECK(u.F.size() == 4 * n && u.UV.size() == 12 * n && u.tag.size() == 4 * n && u.C.size() == u.V.size() && manifoldOk(u, true));
}
TEST(cut_plane) {
  Mesh m = box(Vec3f(0, 0, 0), Vec3f(10, 10, 10), 7);
  colorByPos(m);
  Vec3f n = Vec3f(1, 2, 3).normalized();
  float d = -n.dot(Vec3f(5, 5, 5));
  Mesh a = m, b = m;
  cutPlane(a, n, d, true);
  cutPlane(b, -n, -d, true);
  CHECK(manifoldOk(a, true) && manifoldOk(b, true));
  CHECK_NEAR(meshVolume(a) + meshVolume(b), 1000, 1e-2);
  CHECK_NEAR(meshVolume(a), 500, 1e-2);
  for (auto& v : a.V) CHECK(n.dot(v) + d > -1e-5f);
  CHECK(a.C.size() == a.V.size());
  // Schnitt genau durch vorhandene Eckpunkte / Flächen
  Mesh c = box(Vec3f(0, 0, 0), Vec3f(10, 10, 10), 4);
  cutPlane(c, Vec3f(0, 0, 1), -5, true);
  CHECK(manifoldOk(c, true));
  CHECK_NEAR(meshVolume(c), 500, 1e-3);
  cutPlane(c, Vec3f(0, 0, 1), -5, true);  // erneut an derselben Ebene: nichts ändert sich
  CHECK(manifoldOk(c, true));
  CHECK_NEAR(meshVolume(c), 500, 1e-3);
  // Torus quer: Schnittfläche mit Loch bzw. zwei Schleifen
  Mesh t = torus(20, 5, 100, 40), u = t;
  double v = meshVolume(t);
  cutPlane(t, Vec3f(0, 0, 1), -1.3f, true);
  CHECK(manifoldOk(t, true) && meshVolume(t) > 0 && meshVolume(t) < v / 2);
  cutPlane(u, Vec3f(1, 0, 0), 0, true);
  CHECK(manifoldOk(u, true));
  CHECK_NEAR(meshVolume(u), v / 2, v * 0.01);
  // Schnitt durch ein Loch: Deckel trotzdem, Rest-Loch bleibt
  Mesh s = sphere(10, 60, 30);
  std::vector<uint8_t> del(s.F.size(), 0);
  for (size_t f = 0; f < s.F.size(); f++) del[f] = (s.V[s.F[f][0]] - Vec3f(10, 0, 0)).norm() < 4;
  removeFaces(s, del);
  cutPlane(s, Vec3f(0, 0, 1), 0.1f, true);
  CHECK(manifoldOk(s, false));
  CHECK(findHoles(s).size() == 1);
  fillHoles(s, 0, HoleFill::Flat);
  CHECK(manifoldOk(s, true));
  Mesh g = box(Vec3f(0, 0, 0), Vec3f(1, 1, 1));
  cutPlane(g, Vec3f(0, 0, 1), -5, true);
  CHECK(g.F.empty());
}
TEST(random_chain) {  // zufällige Bearbeitungsfolgen: Ergebnis bleibt stets eine saubere Mannigfaltigkeit
  for (int seed = 0; seed < 25; seed++) {
    rng.seed(seed);
    Mesh m = torus(20, 5 + (float)(rng() % 9), 20 + rng() % 40, 10 + rng() % 20);
    for (auto& v : m.V) v += 0.2f * Vec3f(gauss(), gauss(), gauss());
    colorByPos(m);
    for (int step = 0; step < 6 && !m.empty(); step++) {
      std::vector<uint8_t> del(m.F.size(), 0);  // Löcher reißen
      for (int i = 0; i < 6; i++) del[rng() % del.size()] = 1;
      Vec3f c = m.V[rng() % m.V.size()];
      for (size_t f = 0; f < del.size(); f++) if ((m.V[m.F[f][0]] - c).norm() < 3) del[f] = 1;
      removeFaces(m, del);
      if (m.empty()) break;
      int op = rng() % 5;
      if (op == 0) cutPlane(m, Vec3f(gauss(), gauss(), gauss()), 8, true);
      else if (op == 1) decimate(m, std::max<size_t>(40, m.F.size() / 3));
      else if (op == 2) remeshIsotropic(m, 1.5f, 2);
      else if (op == 3 && m.F.size() < 20000) subdivide(m);
      else smoothTaubin(m, 3);
      fillHoles(m, 0, rng() % 2 ? HoleFill::Smooth : HoleFill::Flat);
      CHECK(manifoldOk(m, true));
      CHECK(m.C.size() == m.V.size());
    }
  }
}
TEST(spatial) {
  Mesh m = sphere(10, 80, 40);
  MeshIndex idx(m);
  std::vector<Vec3f> P;
  for (int i = 0; i < 3000; i++) P.push_back(8 * Vec3f(gauss(), gauss(), gauss()));
  PointIndex pi(P);
  for (int i = 0; i < 100; i++) {
    Vec3f q = 8 * Vec3f(gauss(), gauss(), gauss());
    int b = 0;
    for (int k = 0; k < 3000; k++) if ((P[k] - q).norm() < (P[b] - q).norm()) b = k;
    CHECK(pi.nearest(q) == b);
    std::vector<int> id;
    std::vector<float> d2;
    pi.knn(q, 7, id, d2);
    CHECK(id.size() == 7 && id[0] == b && std::is_sorted(d2.begin(), d2.end()));
    pi.radius(q, 3, id);
    size_t c = 0;
    for (auto& p : P) c += (p - q).squaredNorm() <= 9;
    CHECK(id.size() == c);
    auto cl = idx.closest(q);
    CHECK(cl.face >= 0);
    CHECK_NEAR(cl.dist, std::fabs(q.norm() - 10), 0.05);
    Vec3f dir = Vec3f(gauss(), gauss(), gauss()).normalized();
    auto h = idx.raycast(Vec3f(1, 0, 0), dir);
    CHECK(h.face >= 0);
    CHECK_NEAR(h.p.norm(), 10, 0.05);
    CHECK_NEAR(h.bary.sum(), 1, 1e-4);
  }
  CHECK(idx.raycast(Vec3f(0, 0, 20), Vec3f(0, 0, 1)).face < 0);
  CHECK(idx.closest(Vec3f(0, 0, 20), 5).face < 0);
  for (int n = 1; n < 30; n++) {  // kleine Bäume: alle Aufteilungen
    Mesh q = m;
    q.F.resize(n);
    MeshIndex k(q);
    auto c = k.closest(Vec3f(0, 0, 12));
    CHECK(c.face >= 0);
    CHECK_NEAR(c.dist, 2, 1e-3);
  }
}
TEST(deviation_sign) {
  Mesh a = box(Vec3f(1, 1, 1), Vec3f(9, 9, 9), 3), b = box(Vec3f(0, 0, 0), Vec3f(10, 10, 10), 5), c = box(Vec3f(-1, -1, -1), Vec3f(11, 11, 11), 1);
  for (float x : deviation(a, b, 5)) CHECK_NEAR(x, -1, 1e-4);
  for (float x : deviation(c, b, 5)) CHECK_NEAR(x, std::sqrt(3), 1e-4);
  for (float x : deviation(c, b, 1)) CHECK(std::isnan(x));
}
TEST(cloud) {
  PointCloud c = samplePoints(sphere(20, 100, 50), 40000);
  CHECK(c.size() == 40000 && c.N.size() == 40000);
  Vec3f m = Vec3f::Zero();
  for (auto& p : c.P) m += p / 40000;
  CHECK(m.norm() < 0.2f);
  PointCloud o = c;
  for (int i = 0; i < 100; i++) { o.P.push_back(30 * Vec3f(gauss(), gauss(), gauss()).normalized()); o.N.push_back(Vec3f(0, 0, 1)); }
  PointCloud o2 = o;
  int r = removeOutliers(o, 12, 3);
  CHECK(r >= 95 && r < 600);
  CHECK(removeIsolatedClusters(o2, 1.5f, 0.05f) == 100);
  PointCloud v = c;
  voxelDownsample(v, 2);
  CHECK(v.size() > 800 && v.size() < 3000 && v.N.size() == v.size());
  PointCloud e = c;
  e.N.clear();
  estimateNormals(e, 12);
  size_t good = 0;
  for (size_t i = 0; i < e.size(); i++) good += e.N[i].dot(e.P[i].normalized()) > 0.95f;
  CHECK(good > e.size() * 0.99);
  Vec3f eye(0, 0, 100);
  estimateNormals(e, 12, &eye);
  for (size_t i = 0; i < e.size(); i += 100) CHECK(e.N[i].dot(eye - e.P[i]) >= 0);
  PointCloud s = c;
  for (auto& p : s.P) p += p.normalized() * 0.1f * gauss();
  auto rms = [](const PointCloud& q) { double a = 0; for (auto& p : q.P) a += std::pow(p.norm() - 20, 2); return std::sqrt(a / q.size()); };
  double b = rms(s);
  smoothMls(s, 1.5f);
  printf("  MLS: %.3f -> %.3f mm\n", b, rms(s));
  CHECK(rms(s) < 0.45 * b);
  // Farben aus Netz
  Mesh k = box(Vec3f(0, 0, 0), Vec3f(1, 1, 1), 2);
  colorByPos(k);
  PointCloud kc = samplePoints(k, 1000);
  for (size_t i = 0; i < 1000; i += 37) CHECK_NEAR(kc.C[i][0], kc.P[i].x() * 255, 3);
}
TEST(poisson) {
  Mesh src = torus(20, 7, 200, 80);
  colorByPos(src);
  computeNormals(src);
  PointCloud c = samplePoints(src, 100000);
  PoissonOptions o;
  o.depth = 7;
  o.trim = 0;
  Mesh m = poissonMesh(c, o);
  CHECK(manifoldOk(m, true));
  CHECK_NEAR(meshVolume(m) / meshVolume(src), 1, 0.02);
  CHECK(m.C.size() == m.V.size());
  auto d = deviation(m, src, 5);
  double s = 0;
  for (float x : d) s += std::fabs(x);
  printf("  %zu Dreiecke, mittlere Abweichung %.3f mm\n", m.F.size(), s / d.size());
  CHECK(s / d.size() < 0.08);
  for (size_t v = 0; v < m.V.size(); v += 199) CHECK_NEAR(m.C[v][2], (m.V[v].z() + 7) / 14 * 255, 12);
  // halbe Wolke + Beschneiden -> offener Rand, keine Blase
  PointCloud h;
  for (size_t i = 0; i < c.size(); i++) if (c.P[i].x() > 0) { h.P.push_back(c.P[i]); h.N.push_back(c.N[i]); }
  o.trim = 6;
  Mesh t = poissonMesh(h, o);
  CHECK(manifoldOk(t, false));
  CHECK(!meshStats(t).closed);
  CHECK(bboxOf(t.V).lo.x() > -3);
  // ebene Wolke ohne Normalen, unbeschnitten: verlässt den Rechenwürfel, muss trotzdem geschlossen sein
  PointCloud w;
  std::uniform_real_distribution<float> U(-30, 30);
  for (int i = 0; i < 5000; i++) w.P.push_back(Vec3f(U(rng), U(rng), 1000));
  o.trim = 0;
  o.depth = 6;
  CHECK(manifoldOk(poissonMesh(w, o), true));
}
TEST_MAIN()

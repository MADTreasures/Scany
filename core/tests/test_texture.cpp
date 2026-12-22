// Tests der Texturierung: Kugeln/Quader mit rechnerischer Farbe, in synthetische Kamerabilder gerendert.
#include <algorithm>
#include <map>
#include <random>

#include "check.h"
#include "geom/texture.h"
using namespace scany;

namespace {
Vec3f colorAt(const Vec3f& p) {
  return Vec3f(128 + 60 * std::sin(p.x() * 0.35f) + 40 * std::cos(p.y() * 0.2f), 120 + 70 * std::sin(p.y() * 0.4f + 0.1f * p.z()),
               130 + 60 * std::cos(p.z() * 0.3f) * std::sin(0.15f * p.x() + 1));
}
struct Ball { Vec3f c; float r; };
Mesh ballMesh(const std::vector<Ball>& bs, int n) {
  Mesh m;
  for (auto& b : bs) {
    const int o = (int)m.V.size();
    for (int i = 0; i <= n; i++) for (int j = 0; j < 2 * n; j++) {
      const float t = (float)M_PI * i / n, f = (float)M_PI * j / n;
      m.V.push_back(b.c + b.r * Vec3f(std::sin(t) * std::cos(f), std::sin(t) * std::sin(f), std::cos(t)));
    }
    auto id = [&](int i, int j) { return o + i * 2 * n + j % (2 * n); };
    for (int i = 0; i < n; i++) for (int j = 0; j < 2 * n; j++) {
      if (i > 0) m.F.push_back(Vec3i(id(i, j), id(i + 1, j), id(i, j + 1)));
      if (i < n - 1) m.F.push_back(Vec3i(id(i, j + 1), id(i + 1, j), id(i + 1, j + 1)));
    }
  }
  // Pole zusammenfassen: alle Punkte einer Polreihe sind identisch -> auf ersten umbiegen
  for (auto& f : m.F) for (int k = 0; k < 3; k++) {
    const int per = (n + 1) * 2 * n, b = f[k] / per, l = f[k] % per;
    if (l < 2 * n) f[k] = b * per;
    if (l >= n * 2 * n) f[k] = b * per + n * 2 * n;
  }
  return m;
}
TextureViewInfo lookAt(const Vec3f& eye, const Vec3f& target, int w, int h, float f) {
  TextureViewInfo v;
  v.w = w; v.h = h; v.fx = v.fy = f; v.cx = w / 2.f - 0.5f; v.cy = h / 2.f - 0.5f;
  const Vec3f z = (target - eye).normalized();
  Vec3f up(0, 1, 0);
  if (std::fabs(z.dot(up)) > 0.95f) up = Vec3f(1, 0, 0);
  const Vec3f x = (-up).cross(z).normalized() * 1.f, y = z.cross(x);
  Mat3f R;
  R.row(0) = x; R.row(1) = y; R.row(2) = z;
  v.camFromModel.linear() = R;
  v.camFromModel.translation() = -R * eye;
  return v;
}
ImageU8 render(const TextureViewInfo& v, const std::vector<Ball>& bs, float gain, int div = 1) {
  ImageU8 im(v.w / div, v.h / div, 3);
  const Pose T = v.camFromModel.inverse();
  const Vec3f o = T.translation();
  for (int y = 0; y < im.h; y++) for (int x = 0; x < im.w; x++) {
    const float u = (x + 0.5f) * div - 0.5f, w = (y + 0.5f) * div - 0.5f;
    const Vec3f d = (T.linear() * Vec3f((u - v.cx) / v.fx, (w - v.cy) / v.fy, 1)).normalized();
    float best = 1e30f;
    for (auto& b : bs) {
      const Vec3f oc = o - b.c;
      const float B = oc.dot(d), C = oc.squaredNorm() - b.r * b.r, D = B * B - C;
      if (D > 0 && -B - std::sqrt(D) > 0) best = std::min(best, -B - std::sqrt(D));
    }
    Vec3f c(255, 0, 255);  // Hintergrund in Signalfarbe
    if (best < 1e29f) c = colorAt(o + best * d) * gain;
    for (int k = 0; k < 3; k++) im.at(x, y, k) = (uint8_t)std::clamp(c[k] + 0.5f, 0.f, 255.f);
  }
  return im;
}
Vec3f texAt(const Mesh& m, const Vec2f& uv) {
  const ImageU8& t = *m.texture;
  const float x = std::clamp(uv.x() * t.w - 0.5f, 0.f, t.w - 1.001f), y = std::clamp((1 - uv.y()) * t.h - 0.5f, 0.f, t.h - 1.001f);
  const int a = (int)x, b = (int)y;
  Vec3f r;
  for (int k = 0; k < 3; k++) r[k] = (t.at(a, b, k) * (1 - x + a) + t.at(a + 1, b, k) * (x - a)) * (1 - y + b) + (t.at(a, b + 1, k) * (1 - x + a) + t.at(a + 1, b + 1, k) * (x - a)) * (y - b);
  return r;
}
struct Err { double mean = 0, p99 = 0, worst = 0; };
Err atlasError(const Mesh& m, const std::function<bool(const Vec3f&)>& use) {
  std::mt19937 g(3);
  std::uniform_real_distribution<float> U(0, 1);
  std::vector<float> e;
  while (e.size() < 60000) {
    const size_t f = g() % m.F.size();
    float a = U(g), b = U(g);
    if (a + b > 1) { a = 1 - a; b = 1 - b; }
    const Vec3f p = (1 - a - b) * m.V[m.F[f][0]] + a * m.V[m.F[f][1]] + b * m.V[m.F[f][2]];
    if (!use(p)) continue;
    const Vec2f uv = (1 - a - b) * m.UV[3 * f] + a * m.UV[3 * f + 1] + b * m.UV[3 * f + 2];
    e.push_back((texAt(m, uv) - colorAt(p)).cwiseAbs().maxCoeff());
  }
  std::sort(e.begin(), e.end());
  Err r;
  for (float x : e) r.mean += x / e.size();
  r.p99 = e[e.size() * 99 / 100];
  r.worst = e.back();
  return r;
}
// Farbsprung an Kanten, an denen die UV-Karten wechseln
double seamJump(const Mesh& m, size_t* count) {
  std::map<std::pair<int, int>, size_t> he;
  double s = 0;
  size_t n = 0;
  for (size_t f = 0; f < m.F.size(); f++) for (int k = 0; k < 3; k++) he[{m.F[f][k], m.F[f][(k + 1) % 3]}] = 3 * f + k;
  for (auto& [e, h] : he) {
    auto it = he.find({e.second, e.first});
    if (it == he.end() || e.first > e.second) continue;
    const size_t g = it->second;
    auto nxt = [](size_t c) { return c % 3 == 2 ? c - 2 : c + 1; };
    if ((m.UV[h] - m.UV[nxt(g)]).norm() < 1e-5f && (m.UV[nxt(h)] - m.UV[g]).norm() < 1e-5f) continue;
    s += (texAt(m, 0.5f * (m.UV[h] + m.UV[nxt(h)])) - texAt(m, 0.5f * (m.UV[g] + m.UV[nxt(g)]))).cwiseAbs().maxCoeff();
    n++;
  }
  *count = n;
  return n ? s / n : 0;
}
std::vector<TextureViewInfo> ring(int n, int w, int h, float f, float dist, const Vec3f& c = Vec3f::Zero()) {
  std::vector<TextureViewInfo> v;
  for (int i = 0; i < n; i++) {  // Fibonacci-Kugel
    const float z = 1 - 2 * (i + 0.5f) / n, a = 2.39996f * i, r = std::sqrt(1 - z * z);
    v.push_back(lookAt(c + dist * Vec3f(r * std::cos(a), z, r * std::sin(a)), c, w, h, f));
  }
  return v;
}
bool uvValid(const Mesh& m) {
  if (m.UV.size() != 3 * m.F.size() || !m.texture) return false;
  for (auto& u : m.UV) if (!(u.x() >= 0 && u.x() <= 1 && u.y() >= 0 && u.y() <= 1)) return false;
  return true;
}
}  // namespace

TEST(sphere_accuracy_and_occlusion) {
  const std::vector<Ball> bs{{Vec3f(0, 0, 0), 40}, {Vec3f(58, 10, 0), 12}};  // kleine Kugel verdeckt die große teilweise
  Mesh m = ballMesh(bs, 90);
  const auto v = ring(14, 900, 700, 900, 260);
  std::vector<int> loads(v.size(), 0);
  textureMesh(m, v, [&](int i) { loads[i]++; return render(v[i], bs, 1.f); }, {});
  CHECK(uvValid(m));
  for (int l : loads) CHECK(l <= 1);
  const Err e = atlasError(m, [](const Vec3f&) { return true; });
  printf("  Atlas %dx%d, Fehler Mittel %.2f, 99%% %.2f, max %.1f\n", m.texture->w, m.texture->h, e.mean, e.p99, e.worst);
  CHECK(e.mean < 2.0);
  CHECK(e.p99 < 12);
  Mesh c = m;
  textureToVertexColors(c);
  CHECK(c.C.size() == c.V.size());
  double s = 0;
  for (size_t i = 0; i < c.V.size(); i += 7) s += (Vec3f(c.C[i][0], c.C[i][1], c.C[i][2]) - colorAt(c.V[i])).cwiseAbs().maxCoeff();
  s /= (c.V.size() + 6) / 7;
  printf("  Eckpunktfarben: Fehler %.2f\n", s);
  CHECK(s < 5);
}
TEST(seam_levelling) {
  const std::vector<Ball> bs{{Vec3f(0, 0, 0), 40}};
  Mesh m = ballMesh(bs, 90), r = m;
  const auto v = ring(14, 900, 700, 900, 260);
  auto load = [&](int i) { return render(v[i], bs, 0.85f + 0.3f * ((i * 7) % 10) / 9.f); };  // wechselnde Belichtung
  TextureOptions o;
  textureMesh(m, v, load, o);
  o.colorCorrection = false;
  textureMesh(r, v, load, o);
  size_t n = 0;
  const double a = seamJump(m, &n), b = seamJump(r, &n);
  const Err e = atlasError(m, [](const Vec3f&) { return true; }), e0 = atlasError(r, [](const Vec3f&) { return true; });
  printf("  Nahtsprung %.2f (ohne Ausgleich %.2f) an %zu Kanten, Farbfehler %.2f (ohne %.2f)\n", a, b, n, e.mean, e0.mean);
  CHECK(a < 0.25 * b);
  CHECK(a < 3);
  CHECK(e.mean < e0.mean * 1.1);
}
TEST(small_atlas_and_downscaled_images) {
  const std::vector<Ball> bs{{Vec3f(0, 0, 0), 40}};
  Mesh m = ballMesh(bs, 60);
  const auto v = ring(12, 1600, 1200, 1700, 260);
  TextureOptions o;
  o.maxSize = 512;
  textureMesh(m, v, [&](int i) { return render(v[i], bs, 1.f, 2); }, o);  // Lader liefert halbe Auflösung
  CHECK(uvValid(m));
  CHECK(m.texture->w <= 512 && m.texture->h <= 512);
  const Err e = atlasError(m, [](const Vec3f&) { return true; });
  printf("  Atlas %dx%d, Fehler Mittel %.2f, 99%% %.2f\n", m.texture->w, m.texture->h, e.mean, e.p99);
  CHECK(e.mean < 4);
}
TEST(unseen_uses_vertex_colors) {
  const std::vector<Ball> bs{{Vec3f(0, 0, 0), 40}};
  Mesh m = ballMesh(bs, 60);
  for (auto& p : m.V) { const Vec3f c = colorAt(p); m.C.push_back({(uint8_t)c[0], (uint8_t)c[1], (uint8_t)c[2], 255}); }
  std::vector<TextureViewInfo> v{lookAt(Vec3f(0, 0, 260), Vec3f::Zero(), 900, 700, 900), lookAt(Vec3f(120, 0, 230), Vec3f::Zero(), 900, 700, 900)};
  Mesh m2 = m;
  textureMesh(m, v, [&](int i) { return render(v[i], bs, 1.f); }, {});
  CHECK(uvValid(m));
  const Err e = atlasError(m, [](const Vec3f& p) { return p.z() < -10; }), f = atlasError(m, [](const Vec3f& p) { return p.z() > 15; });
  printf("  ohne Bild: Fehler %.2f, mit Bild %.2f\n", e.mean, f.mean);
  CHECK(e.mean < 6);
  CHECK(f.mean < 3);
  // Lader schlägt fehl -> Farben aus Eckpunkten statt Absturz
  textureMesh(m2, v, [&](int i) { return i ? render(v[i], bs, 1.f) : ImageU8(); }, {});
  const Err g = atlasError(m2, [](const Vec3f&) { return true; });
  printf("  mit fehlendem Bild: Fehler %.2f\n", g.mean);
  CHECK(g.mean < 8);
}
TEST(errors_and_colors) {
  Mesh e;
  bool t = false;
  try { textureMesh(e, {}, {}, {}); } catch (const Error&) { t = true; }
  CHECK(t);
  t = false;
  try { textureToVertexColors(e); } catch (const Error&) { t = true; }
  CHECK(t);
  PointCloud c;
  c.P.resize(2);
  c.C = {{100, 150, 200, 255}, {10, 20, 30, 77}};
  PointCloud d = c;
  adjustColors(d, {});
  for (int k = 0; k < 3; k++) CHECK_NEAR(d.C[0][k], c.C[0][k], 1);
  CHECK(d.C[1][3] == 77);
  ColorAdjust a;
  a.saturation = 0;
  d = c;
  adjustColors(d, a);
  CHECK(d.C[0][0] == d.C[0][1] && d.C[0][1] == d.C[0][2]);
  a = {};
  a.brightness = 0.3f;
  a.temperature = 0.5f;
  Mesh m;
  m.C = c.C;
  m.texture = std::make_shared<ImageU8>(2, 2, 3, 100);
  auto old = m.texture;
  adjustColors(m, a);
  CHECK(m.C[0][0] > 110);
  CHECK(old->px[0] == 100 && m.texture->px[0] > 110 && m.texture->px[0] > m.texture->px[2]);
}
TEST(large) {
  const std::vector<Ball> bs{{Vec3f(0, 0, 0), 40}};
  Mesh m = ballMesh(bs, 354);
  const auto v = ring(100, 1280, 960, 1250, 260);
  std::vector<ImageU8> img;
  for (auto& x : v) img.push_back(render(x, bs, 1.f, 2));
  auto t0 = std::chrono::steady_clock::now();
  textureMesh(m, v, [&](int i) { return img[i]; }, {});
  const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const Err e = atlasError(m, [](const Vec3f&) { return true; });
  printf("  %zu Dreiecke, 100 Ansichten: %.2f s, Atlas %dx%d, Fehler %.2f\n", m.F.size(), t, m.texture->w, m.texture->h, e.mean);
  CHECK(t < 90);
  CHECK(e.mean < 4);
}
TEST_MAIN()

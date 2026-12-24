// Prüft Tiefendekodierung, Kalibriermodell und Stereo gegen analytisch bekannte Szenen.
#include "check.h"
#include "mock_otter.h"
#include <random>
#include "sensor/camera.h"
#include "sensor/depth.h"
#include "sensor/stereo.h"
using namespace scany;
using namespace mock;

static usb::FactoryCalib calib(float off = 12.5f) {
  MockOtter m; setCalibration(m, 30, 1100, off);
  usb::FactoryCalib f; f.depth = parseDepthCalib(m.depthCalib); f.cameras = parseCameraParams(m.cameraParams); f.profiles = parseD2C(m.d2c);
  return f;
}
TEST(y14_y10_roundtrip) {
  int w = 64, h = 4; ImageU16 v(w, h);
  std::mt19937 r(3);
  for (auto& p : v.px) p = r() & 0x3fff;
  std::vector<uint8_t> b(w * h * 14 / 8);
  for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) for (int i = 0; i < 14; i++) if (v.at(x, y) >> (13 - i) & 1) { int bit = x * 14 + i; b[y * w * 14 / 8 + bit / 8] |= 0x80 >> (bit & 7); }
  ImageU16 o; unpackY14(b.data(), w, h, o, false); CHECK(o.px == v.px);
  unpackY14(b.data(), w, h, o, true); CHECK(o.at(0, 1) == v.at(w - 1, 1) && o.at(w - 1, 3) == v.at(0, 3));
  std::vector<uint8_t> c(w * h * 10 / 8);
  for (auto& p : v.px) p &= 0x3ff;
  for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) for (int i = 0; i < 10; i++) if (v.at(x, y) >> (9 - i) & 1) { int bit = x * 10 + i; c[y * w * 10 / 8 + bit / 8] |= 0x80 >> (bit & 7); }
  unpackY10(c.data(), w, h, o, false); CHECK(o.px == v.px);
}
TEST(rig_model_geometry) {
  auto f = calib();
  auto m = buildRig(f, 1280, 800, 1280, 720);
  CHECK_NEAR(m.cx, 1279 - 646.25, 1e-3); CHECK(m.hasColor);
  CHECK_NEAR(m.ccy, 402 - 40, 1e-3); CHECK_NEAR(m.T.x(), -14, 1e-4);
  auto l14 = chipLaw(m, Fmt::Y14), l10 = chipLaw(m, Fmt::Y10);
  // z = bf/(disp+off): Disparität 100 px
  float z = 30 * 1100 / 112.5f;
  CHECK_NEAR(l10.z(400), z, 1e-3); CHECK_NEAR(l14.z(6408), z, 1e-3);
  CHECK_NEAR(stereoLaw(m).z((uint16_t)std::lround(112.5 * 32)), z, 1e-3);     // Rohwert = wahre Disparität (gemessen + Versatz)
  // gespiegeltes Werkssystem und Arbeitssystem müssen denselben Farbpunkt treffen
  Vec3f p(21, -13, 250), q(-21, -13, 250);
  Mat3f R; R = Eigen::AngleAxisf(0.01f, Vec3f(0.2f, 1, 0.1f).normalized());
  Vec3f c = R * q + Vec3f(14, .3f, -1.1f); float x = c.x() / c.z(), y = c.y() / c.z(), r2 = x * x + y * y, k = 1 + r2 * (0.02f - 0.03f * r2);
  float u = (x * k + 2 * .0004f * x * y - .0007f * (r2 + 2 * x * x)) * 1000 + 633, v = (y * k + .0004f * (r2 + 2 * y * y) - 2 * .0007f * x * y) * 1001 + 402 - 40;
  float uu, vv; CHECK(m.colorPixel(p, uu, vv)); CHECK_NEAR(uu, 1279 - u, 0.02); CHECK_NEAR(vv, v, 0.02);
  auto n = RigModel::fromJson(m.toJson()); CHECK_NEAR(n.R(0, 2), m.R(0, 2), 1e-6); CHECK_NEAR(n.dispOffset, 12.5, 1e-6);
}
TEST(garbled_rows_and_filter) {
  ImageU16 r(640, 400);
  for (int y = 0; y < 400; y++) for (int x = 0; x < 640; x++) r.at(x, y) = (uint16_t)(6001 + x * 3 + y);
  for (int y = 200; y < 206; y++) for (int x = 0; x < 640; x++) r.at(x, y) = (uint16_t)(9001 - (y - 200) * 64 * 3 + x % 7);
  int n = clearGarbledRows(r, true);
  CHECK(n >= 20 && n <= 24); CHECK(r.at(300, 203) == 0 && r.at(300, 150) != 0 && r.at(300, 230) != 0);
}

/// Rendert ein Punktmuster auf z = plane + n·xy im Werkssystem in beide Kameras.
static void renderPair(const RigModel& m, std::function<float(float, float)> zOfXY, ImageU8& a, ImageU8& b, unsigned seed, float noise) {
  int W = m.w, H = m.h; a = ImageU8(W, H); b = ImageU8(W, H);
  float cxf = W - 1 - m.cx;                       // Werkssystem
  std::mt19937 rng(seed); std::normal_distribution<float> g(0, noise);
  // Muster als Winkelfunktion eines Projektors zwischen den Kameras
  const int P = 2048; std::vector<float> pat(P * P, 0.15f);
  std::uniform_int_distribution<int> U(2, P - 3);
  for (int i = 0; i < P * P / 28; i++) { int x = U(rng), y = U(rng); for (int dy = -2; dy <= 2; dy++) for (int dx = -2; dx <= 2; dx++) pat[(y + dy) * P + x + dx] += 0.9f * std::exp(-(dx * dx + dy * dy) / 1.6f); }
  auto tex = [&](float u, float v) { u = std::clamp(u, 0.f, P - 2.f); v = std::clamp(v, 0.f, P - 2.f); int i = (int)u, j = (int)v; float s = u - i, t = v - j; const float* q = &pat[j * P + i]; return (1 - t) * ((1 - s) * q[0] + s * q[1]) + t * ((1 - s) * q[P] + s * q[P + 1]); };
  float base = m.baselineFocal / m.fx;            // mm; other-Kamera liegt bei +base (Disparität = x_ref - x_other)
  for (int cam = 0; cam < 2; cam++) for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
    // Strahl durch das Pixel mit z(x,y) schneiden (Festpunkt)
    float off = cam ? base : 0, dx = (x - cxf) / m.fx, dy = (y - m.cy) / m.fy, z = zOfXY(0, 0);
    if (cam) dx = (x + m.dispOffset * 0 - cxf) / m.fx;
    for (int k = 0; k < 12; k++) z = zOfXY(off + dx * z, dy * z);
    float X = off + dx * z, Y = dy * z;
    float v = tex(P / 2 + (X - base / 2) / z * 1400, P / 2 + Y / z * 1400);
    (cam ? b : a).at(x, y) = (uint8_t)std::clamp(20 + 180 * v + g(rng), 0.f, 255.f);
  }
}
static void stereoCase(const char* name, std::function<float(float, float)> z, float minCov, double maxPx = 0.06) {
  auto f = calib(0); auto m = buildRig(f, 1280, 800, 0, 0);
  ImageU8 a, b; renderPair(m, z, a, b, 5, 3.f);
  StereoMatcher s; StereoOptions o; o.zMin = 110; o.zMax = 400;
  ImageU16 out; s.compute(a, b, m, o, out);
  double t0 = nowSec(); s.compute(a, b, m, o, out); double ms = (nowSec() - t0) * 1e3;
  auto law = stereoLaw(m);
  double e2 = 0, bias = 0, p2 = 0; long n = 0, outl = 0; float cxf = m.w - 1 - m.cx;
  for (int y = 0; y < m.h; y++) for (int x = 0; x < m.w; x++) if (uint16_t r = out.at(x, y)) {
    float zz = law.z(r), gt = z((x - cxf) / m.fx * zz, (y - m.cy) / m.fy * zz), e = zz - gt;
    if (std::fabs(e) > 1) { outl++; continue; }
    double ep = m.baselineFocal / zz - m.baselineFocal / gt; p2 += ep * ep; e2 += e * e; bias += e; n++;
  }
  double rms = std::sqrt(e2 / std::max(1l, n));
  printf("    %s: %.0f ms, Abdeckung %.1f %%, Fehler rms %.4f mm, Mittel %.4f mm, Ausreisser %.3f %%, %.3f px\n", name, ms, 100.0 * n / (m.w * m.h), rms, bias / std::max(1l, n), 100.0 * outl / std::max(1l, n), std::sqrt(p2 / std::max(1l, n)));
  CHECK(n > minCov * m.w * m.h); CHECK(std::sqrt(p2 / n) < maxPx); CHECK(std::fabs(bias / n) < 0.035); CHECK(outl < 0.002 * n);
}
TEST(stereo_plane) { stereoCase("Ebene 250 mm", [](float, float) { return 250.f; }, 0.7f); }
TEST(stereo_tilted) { stereoCase("30° geneigt", [](float x, float y) { return 240 + 0.577f * x + 0.1f * y; }, 0.6f); }
TEST(stereo_sphere) { stereoCase("Kugel r=60", [](float x, float y) { float r2 = x * x + y * y; return r2 < 55 * 55 ? 260 - std::sqrt(3600 - r2) : 260.f - std::sqrt(3600.f - 55 * 55); }, 0.55f, 0.08 /* steile Flanken */); }
TEST(stereo_live_step2_with_prior) {
  auto f = calib(0); auto m = buildRig(f, 1280, 800, 0, 0);
  ImageU8 a, b; auto z = [](float x, float y) { return 250 + 0.3f * x; }; renderPair(m, z, a, b, 9, 3.f);
  StereoMatcher s; StereoOptions o; o.zMin = 110; o.zMax = 400; o.step = 2; o.iterations = 1; o.usePrior = true;
  ImageU16 out; s.compute(a, b, m, o, out);
  double t0 = nowSec(); for (int i = 0; i < 4; i++) s.compute(a, b, m, o, out);
  printf("    %.0f ms/Bild, Abdeckung %.2f\n", (nowSec() - t0) * 250, s.coverage());
  CHECK(out.w == 640 && out.h == 400 && s.coverage() > 0.6f);
  auto law = stereoLaw(m); auto h = strided(m, 2); double e2 = 0; long n = 0; float cxf = m.w - 1 - m.cx;
  for (int y = 0; y < 400; y++) for (int x = 0; x < 640; x++) if (uint16_t r = out.at(x, y)) { float zz = law.z(r), gt = z((2 * x - cxf) / m.fx * zz, 0), e = zz - gt; if (std::fabs(e) < 1) { e2 += e * e; n++; } }
  CHECK(h.w == 640); CHECK(std::sqrt(e2 / n) < 0.16);
}
// Sparbetrieb der App: Jedes Bild wird nur auf jedem vierten Pixel gerechnet (in der Mitte der 2x2-Blöcke des dichten Rasters),
// dicht nur für Schlüsselbilder. Beide Raster müssen dieselbe Fläche am selben Ort liefern, sonst passen Verfolgung und Modell
// nicht zusammen: auf einer in beiden Richtungen geneigten Ebene fiele schon ein Versatz von 0,2 Pixeln als Tiefenfehler auf.
TEST(stereo_sparse_grid_matches_dense) {
  auto f = calib(0); auto m = buildRig(f, 1280, 800, 0, 0);
  ImageU8 a, b; renderPair(m, [](float x, float y) { return 240 + 0.4f * x + 0.4f * y; }, a, b, 7, 3.f);
  StereoMatcher s; StereoOptions o; o.zMin = 110; o.zMax = 400; o.step = 2;
  ImageU16 dense, sparse, again;
  s.search(a, b, m, o);
  s.refine(a, b, m, o, 4, sparse, 1);
  double t0 = nowSec(); s.refine(a, b, m, o, 4, sparse, 1); double msSparse = (nowSec() - t0) * 1e3;
  t0 = nowSec(); s.refine(a, b, m, o, 2, dense); double msDense = (nowSec() - t0) * 1e3;
  s.compute(a, b, m, o, again);                                   // compute() = search() + refine(step)
  CHECK(dense.w == 640 && dense.h == 400 && sparse.w == 320 && sparse.h == 200 && again.px == dense.px);
  auto law = stereoLaw(m); ImageF zd; downsampleDepth(dense, law, 2, zd);
  double sum = 0, s2 = 0; long n = 0, nd = 0;
  for (auto v : dense.px) nd += v != 0;
  for (int y = 0; y < 200; y++) for (int x = 0; x < 320; x++) if (sparse.at(x, y) && zd.at(x, y) > 0) { double e = law.z(sparse.at(x, y)) - zd.at(x, y); if (std::fabs(e) < 1) { sum += e; s2 += e * e; n++; } }
  printf("    dicht %ld Punkte in %.0f ms, sparsam %ld in %.0f ms; Unterschied im Mittel %.4f mm, rms %.4f mm\n", nd, msDense, n, msSparse, sum / std::max(1l, n), std::sqrt(s2 / std::max(1l, n)));
  CHECK(n > 0.6 * 320 * 200); CHECK(std::fabs(sum / n) < 0.012); CHECK(std::sqrt(s2 / n) < 0.15);
}
TEST_MAIN()

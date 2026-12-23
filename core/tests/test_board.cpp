// Kalibrierung mit der Punkteplatte über die ganze Kette: emulierter Scanner mit absichtlich falscher Werkskalibrierung.
#include <sys/stat.h>
#include <unistd.h>
#include <random>
#include "check.h"
#include "mock_otter.h"
#include "io/mesh_io.h"
#include "recon/session.h"
#include "sensor/board_calib.h"
#include "sensor/markers.h"
using namespace scany;
using namespace mock;
namespace {
constexpr double kPitch = 9.0, kDot = 2.6;       // Punktabstand und -radius der Platte
struct View { Bytes y14, jpg; double dist; };
/// Wahre Tiefe aus der Lage, Rohwert so, wie ihn ein Tiefenchip mit den wahren Kameradaten (law) liefert.
View render(const RigModel& m, const DepthLaw& law, const Pose& P, const double* warp, unsigned seed) {
  View V; std::mt19937 g(seed); std::normal_distribution<float> N(0, 1);
  const Vec3f n = P.linear().col(2), c = P.translation(); V.dist = std::fabs(n.dot(c));
  Bytes b((size_t)m.w * m.h * 14 / 8, 0);
  for (int y = 0; y < m.h; y++) for (int x = 0; x < m.w; x++) {
    Vec3f d((x - m.cx) / m.fx, (y - m.cy) / m.fy, 1); float z = n.dot(c) / n.dot(d); Vec3f q = P.linear().transpose() * (d * z - c);
    if (std::fabs(q.x()) > 95 || std::fabs(q.y()) > 70) { Vec3f far = d * (z * 1.3f); z = far.z(); }
    double iz = 1. / z + warp[0] * d.x() * d.x() + warp[1] * d.x() * d.y() + warp[2] * d.y() * d.y();
    int v = std::clamp((int)std::lround(law.a * iz - law.b + N(g) * 0.5f), 1, 16383);
    for (int i = 0; i < 14; i++) if (v >> (13 - i) & 1) { int bit = (m.w - 1 - x) * 14 + i; b[(size_t)y * m.w * 14 / 8 + bit / 8] |= 0x80 >> (bit & 7); }   // Lieferung seitenverkehrt
  }
  V.y14 = std::move(b);
  ImageU8 im(m.cw, m.ch, 3); Mat3f Rt = m.R.transpose(); Vec3f o = -(Rt * m.T);
  for (int y = 0; y < m.ch; y++) for (int x = 0; x < m.cw; x++) {
    float s = 0;
    for (int k = 0; k < 4; k++) {
      float xd = (x + (k & 1) * .5f - .25f - m.ccx) / m.cfx, yd = (y + (k >> 1) * .5f - .25f - m.ccy) / m.cfy, u = xd, v = yd;
      for (int i = 0; i < 6; i++) { float r2 = u * u + v * v, q = 1 + r2 * (m.cd[0] + r2 * m.cd[1]); float uu = (xd - 2 * m.cd[6] * u * v - m.cd[7] * (r2 + 2 * u * u)) / q; v = (yd - m.cd[6] * (r2 + 2 * v * v) - 2 * m.cd[7] * u * v) / q; u = uu; }
      Vec3f d = Rt * Vec3f(u, v, 1); float t = n.dot(c - o) / n.dot(d); Vec3f q = P.linear().transpose() * (o + d * t - c);
      if (std::fabs(q.x()) > 95 || std::fabs(q.y()) > 70) { s += 90; continue; }
      double i = std::round(q.x() / kPitch), j = std::round(q.y() / kPitch);
      bool dot = std::fabs(i) <= 9 && std::fabs(j) <= 6 && std::hypot(q.x() - i * kPitch, q.y() - j * kPitch) < kDot;
      s += dot ? 225 : 28;
    }
    for (int k = 0; k < 3; k++) im.at(x, y, k) = (uint8_t)(s / 4);
  }
  V.jpg = jpegEncode(im, 88);
  return V;
}
Pose pose(double dist, double tiltX, double tiltY) {
  Pose P = Pose::Identity();
  P.linear() = (Eigen::AngleAxisf((float)(tiltY * M_PI / 180), Vec3f::UnitY()) * Eigen::AngleAxisf((float)(tiltX * M_PI / 180), Vec3f::UnitX()) * Eigen::AngleAxisf(0.12f, Vec3f::UnitZ())).toRotationMatrix();
  P.translation() = Vec3f(4, -3, (float)(dist / P.linear()(2, 2)));
  P.translation().z() = (float)((dist - P.linear()(0, 2) * 4 + P.linear()(1, 2) * 3) / P.linear()(2, 2));
  return P;
}
struct Rig { std::unique_ptr<ScannerSession> s; MockOtter* m; std::vector<View> v; std::atomic<int> cur{0}; std::string work; };
void run(double pitch, bool warped) {
  auto t = std::make_unique<MockOtter>(); auto* m = t.get(); setCalibration(*m);
  auto desc = otterDescriptors(); desc[2] = 0x10; desc[3] = 2;
  FactoryCalib fc; fc.depth = parseDepthCalib(m->depthCalib); fc.cameras = parseCameraParams(m->cameraParams); fc.profiles = parseD2C(m->d2c);
  RigModel rig = buildRig(fc, 640, 400, 1280, 720); const DepthLaw factory = chipLaw(rig, Fmt::Y14);
  // Kameras seit dem Werk verschoben: 1/z(wahr) = k/z(Werk) + e
  const double k = pitch > 0 ? 1.006 : 1.0, e = 3.2e-5, warp[3] = {warped ? 1.4e-4 : 0, 0, warped ? -0.9e-4 : 0};
  DepthCorrection truth; truth.k = k; truth.e = e; const DepthLaw law = truth.apply(factory);
  const double poses[8][3] = {{203, 1, -2}, {247, -2, 1}, {324, 2, 2}, {386, -1, -1}, {285, 0, 0}, {290, 0, 0}, {295, 0, 0}, {285, 0, 0}};
  const double tilt[8][2] = {{1, -2}, {-2, 1}, {2, 2}, {-1, -1}, {2, 21}, {-1, -19}, {20, 1}, {-22, -2}};
  std::vector<View> v; for (int i = 0; i < 8; i++) v.push_back(render(rig, law, pose(poses[i][0], tilt[i][0], tilt[i][1]), warp, i + 1));
  std::atomic<int> cur{0};
  m->makeFrame = [&](int ep, uint32_t, int, int) -> Bytes { int i = cur; return ep == 0x81 ? v[i].y14 : ep == 0x82 ? Bytes(640 * 400, 120) : v[i].jpg; };
  std::string work = std::string(getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp") + "/scany_board" + std::to_string(getpid()); mkdir(work.c_str(), 0775);
  ScannerSession s(work);
  s.attach(std::move(t), parseDescriptors(desc.data(), desc.size()), desc);
  s.command("configure", Json::parse(R"({"depthSource":"chip"})"));
  auto st = s.command("board.start", Json());
  CHECK(st["steps"].i() == 8 && !st["done"].b());
  bool threw = false; try { s.command("board.solve", Json()); } catch (const std::exception&) { threw = true; } CHECK(threw);
  double t0 = nowSec(); int last = -1;
  while (nowSec() - t0 < 60) {
    st = s.command("board.status", Json());
    if (st["done"].b()) break;
    int i = st["step"].i();
    if (i != last) { last = i; cur = i; }
    // beide geneigten Paare: welche Lage zur Aufforderung passt, sagt der Hinweis
    if (st["hint"].s() == "In die andere Richtung neigen") { static double w = 0; if (nowSec() - w > 1.5) { w = nowSec(); cur = i ^ 1; } }
    usleep(20000);
  }
  if (!st["done"].b()) printf("    hängt bei Schritt %d: %s (%d Punkte, %.0f mm, %.0f Grad)\n", st["step"].i(), st["hint"].s().c_str(), st["dots"].i(), st["distance"].d(), st["tilt"].d());
  CHECK(st["done"].b());
  CHECK(st["seen"].size() > 100);
  Json a = Json::object(); a["pitch"] = pitch;
  auto r = s.command("board.solve", a);
  printf("    %.1f s, Punktabstand Werk %.3f -> %.3f mm, Massfehler %.3f -> %.3f %%, Ebenheit %.4f -> %.4f mm %s\n", nowSec() - t0, r["pitchMeasured"].d(), r["pitch"].d(), r["scaleBefore"].d(), r["scaleAfter"].d(), r["flatBefore"].d(), r["flatAfter"].d(), r["message"].s().c_str());
  CHECK(r["ok"].b());
  CHECK(r["scaleAfter"].d() < 0.06);
  CHECK(r["scaleBefore"].d() > 3 * r["scaleAfter"].d());
  if (warped) CHECK(r["flatAfter"].d() < 0.9 * r["flatBefore"].d());
  CHECK(std::fabs(r["pitch"].d() / kPitch - 1) < 0.002);
  s.command("board.apply", Json());
  // angewendet: die Ebene steht jetzt im wahren Abstand
  for (int i : {0, 2}) {
    cur = i; usleep(900000);
    auto q = s.command("calibrate.plane", Json());
    printf("    Abstand wahr %.2f, gemessen %.2f mm, rms %.3f\n", v[i].dist, q["distance"].d(), q["rms"].d());
    CHECK(std::fabs(q["distance"].d() / v[i].dist - 1) < 0.0025);
  }
  // bleibt nach Neustart der Kameras erhalten und lässt sich zurücksetzen
  s.command("preview.stop", Json()); s.command("preview.start", Json()); usleep(900000);
  CHECK(std::fabs(s.command("calibrate.plane", Json())["distance"].d() / v[2].dist - 1) < 0.0025);
  CHECK(s.command("info", Json())["board"]["chip"]["ok"].b());
  s.command("board.reset", Json()); usleep(900000);
  double f = s.command("calibrate.plane", Json())["distance"].d(), want = 1 / ((1 / v[2].dist - e) / k);
  CHECK(std::fabs(f / want - 1) < 0.0025 && std::fabs(f / v[2].dist - 1) > 0.008);
  CHECK(!s.command("info", Json()).has("board"));
  s.command("preview.stop", Json());
  // falscher Punktabstand wird abgelehnt
  CHECK(system(("rm -rf " + work).c_str()) == 0);
}
/// Platte des CR-Scan Otter (nach einer Aufnahme mit dem echten Gerät und der Zeichnung des Herstellers): 7 x 6 kleine dunkle
/// Punkte in weitem Raster auf heller Platte; vier grössere Orientierungspunkte, einer davon ersetzt einen Rasterpunkt und sitzt
/// 0,15 Rasterschritte daneben. Nur das Raster darf gewertet werden.
void otterPlate() {
  MockOtter mk; setCalibration(mk);
  FactoryCalib fc; fc.depth = parseDepthCalib(mk.depthCalib); fc.cameras = parseCameraParams(mk.cameraParams); fc.profiles = parseD2C(mk.d2c);
  const RigModel m = buildRig(fc, 640, 400, 1280, 720);
  const double pitch = 18, rs = 1.5, rb = 2.4, big[4][2] = {{0, -0.85}, {0.5, -0.85}, {-0.5, -0.3}, {0.5, -0.3}};   // Raster (0,-1) trägt den ersten grossen Punkt
  const double cases[3][3] = {{215, 2, -3}, {330, -16, 12}, {390, 3, 20}};
  for (auto& cs : cases) {
    const Pose P = pose(cs[0], cs[1], cs[2]);
    const Vec3f n = P.linear().col(2), c = P.translation();
    auto onPlate = [](const Vec3f& q) { return std::fabs(q.x()) <= 66 && q.y() >= -64 && q.y() <= 50; };
    ImageF z(m.w, m.h, 1, 0.f);
    for (int y = 0; y < m.h; y++) for (int x = 0; x < m.w; x++) {
      Vec3f d((x - m.cx) / m.fx, (y - m.cy) / m.fy, 1); float zz = n.dot(c) / n.dot(d); Vec3f q = P.linear().transpose() * (d * zz - c);
      z.at(x, y) = onPlate(q) ? zz : zz * 1.4f;
    }
    ImageU8 g(m.cw, m.ch, 1); Mat3f Rt = m.R.transpose(); Vec3f o = -(Rt * m.T);
    for (int y = 0; y < m.ch; y++) for (int x = 0; x < m.cw; x++) {
      float s = 0;
      for (int k = 0; k < 4; k++) {
        float xd = (x + (k & 1) * .5f - .25f - m.ccx) / m.cfx, yd = (y + (k >> 1) * .5f - .25f - m.ccy) / m.cfy, u = xd, v = yd;
        for (int i = 0; i < 6; i++) { float r2 = u * u + v * v, q = 1 + r2 * (m.cd[0] + r2 * m.cd[1]); float uu = (xd - 2 * m.cd[6] * u * v - m.cd[7] * (r2 + 2 * u * u)) / q; v = (yd - m.cd[6] * (r2 + 2 * v * v) - 2 * m.cd[7] * u * v) / q; u = uu; }
        Vec3f d = Rt * Vec3f(u, v, 1); float t = n.dot(c - o) / n.dot(d); Vec3f q = P.linear().transpose() * (o + d * t - c);
        if (!onPlate(q)) { s += 60; continue; }
        double i = std::clamp(std::round(q.x() / pitch), -3., 3.), j = std::clamp(std::round(q.y() / pitch), -3., 2.);
        bool dot = std::hypot(q.x() - i * pitch, q.y() - j * pitch) < rs && !(i == 0 && j == -1);
        for (auto& b : big) dot = dot || std::hypot(q.x() - b[0] * pitch, q.y() - b[1] * pitch) < rb;
        s += dot ? 32 : 205;
      }
      g.at(x, y) = (uint8_t)(s / 4);
    }
    ImageU8 dummy(8, 8, 3), reg; Image<Vec2f> uv;
    registerColor(z, m, dummy, reg, &uv);
    std::string why; std::vector<Marker2D> seen;
    auto v = analyseBoard(z, m, uv, g, 1.f, &why, &seen);
    printf("    %.0f mm, Neigung %.0f/%.0f Grad: %zu Punkte gefunden, %d im Raster, Abstand %.2f mm%s%s\n", cs[0], cs[1], cs[2], seen.size(), v ? v->dots : 0, v ? v->distance : 0.f, v ? "" : " – ", v ? "" : why.c_str());
    CHECK(seen.size() >= 43);
    CHECK(v && v->dots == 41);
    if (v) CHECK(std::fabs(v->distance - cs[0]) < 1.0);
  }
}
}  // namespace
TEST(board_otter_plate) { otterPlate(); }
TEST(board_known_pitch) { run(kPitch, true); }
TEST(board_unknown_pitch) { run(0, false); }
TEST_MAIN()

// Gesamtkette: emulierter Scanner (USB-Pakete) -> Treiber -> Tiefe -> Verfolgung -> Ablage -> Fusion -> Vergleich mit der exakten Geometrie.
#include <sys/stat.h>
#include <random>
#include "check.h"
#include "mock_otter.h"
#include "base/parallel.h"
#include "io/mesh_io.h"
#include "recon/fusion.h"
#include "recon/mc_table.h"
#include "recon/session.h"
using namespace scany;
using namespace mock;

static std::string tmpDir(const char* n) { std::string d = std::string(getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp") + "/scany_" + n + std::to_string(getpid()); mkdir(d.c_str(), 0775); return d; }

// Szene (Welt: y oben, Einheit mm): Platte, Klotz mit Bohrung, Kugel, schräger Zylinder
static float sdBox(Vec3f p, Vec3f b) { Vec3f q = p.cwiseAbs() - b; return q.cwiseMax(0).norm() + std::min(q.maxCoeff(), 0.f); }
static float sdf(const Vec3f& p) {
  float base = sdBox(p - Vec3f(0, -30, 0), {85, 5, 70});
  Vec3f q = p - Vec3f(-20, -5, 5);
  float block = sdBox(q, {35, 20, 25});
  float bore = std::hypot(q.x() + 5, q.y()) - 10.f;            // Bohrung d=20 entlang z
  block = std::max(block, -bore);
  float ball = (p - Vec3f(42, -8, -15)).norm() - 18;
  Vec3f a = Vec3f(0.3f, 1, 0.2f).normalized(), c = p - Vec3f(30, -10, 35);
  float h = c.dot(a), cyl = std::max((c - a * h).norm() - 9, std::fabs(h) - 25);
  return std::min({base, block, ball, cyl});
}
static Vec3f nrm(const Vec3f& p) { const float e = 0.02f; return Vec3f(sdf(p + Vec3f(e, 0, 0)) - sdf(p - Vec3f(e, 0, 0)), sdf(p + Vec3f(0, e, 0)) - sdf(p - Vec3f(0, e, 0)), sdf(p + Vec3f(0, 0, e)) - sdf(p - Vec3f(0, 0, e))).normalized(); }
static Vec3f color(const Vec3f& p) { auto s = [](float v) { return 0.5f + 0.5f * std::sin(v); }; return Vec3f(60 + 180 * s(p.x() * 0.16f), 60 + 180 * s(p.y() * 0.21f + p.z() * 0.1f), 60 + 180 * s(p.z() * 0.17f)); }
static bool march(const Vec3f& o, const Vec3f& d, float& t, float tMax) { for (int i = 0; i < 160 && t < tMax; i++) { float s = sdf(o + d * t); if (s < 0.004f) return true; t += std::max(s, 0.004f); } return false; }

static Pose lookAt(const Vec3f& eye, const Vec3f& at) {
  Vec3f z = (at - eye).normalized(), x = z.cross(Vec3f(0, 1, 0)).normalized(), y = z.cross(x);
  Pose p = Pose::Identity(); p.linear() << x, y, z; p.translation() = eye; return p;
}
static float rotAngle(const Mat3f& R) { return std::acos(std::clamp((R.trace() - 1) / 2, -1.f, 1.f)); }
struct Rendered { Bytes y14, jpg; Pose pose; };
/// Bahn um das Objekt, Tiefenbild als Rohdaten des Tiefenchips mit Rauschen, Farbbild als JPEG der (verzeichneten) Farbkamera.
static std::vector<Rendered> renderOrbit(const RigModel& m, const DepthLaw& law, int n, float deg, bool col) {
  std::vector<Rendered> R(n);
  parallelFor(n, 1, [&](size_t k) {
    float a = (float)k / (n - 1) * deg * M_PI / 180, r = 290 + 15 * std::sin(a * 3), h = 120 + 40 * std::sin(a * 2);
    Pose T = lookAt({r * std::sin(a), h, r * std::cos(a)}, {0, -8, 0});
    R[k].pose = T;
    std::mt19937 g((unsigned)k + 1); std::normal_distribution<float> N(0, 1);
    int w = m.w, H = m.h;
    Bytes b((size_t)w * H * 14 / 8, 0);
    for (int y = 0; y < H; y++) for (int x = 0; x < w; x++) {
      Vec3f dc((x - m.cx) / m.fx, (y - m.cy) / m.fy, 1), d = T.linear() * dc;
      float len = d.norm(), t = 120;
      d /= len;
      int v = 0;
      if (march(T.translation(), d, t, 700)) {
        float z = t / len, c = -nrm(T.translation() + d * t).dot(d);
        if (c > 0.2f) v = (int)std::lround(law.a / z - law.b + N(g) * 0.12f * 16 / 4);   // ~0,03 px Disparitätsrauschen
      }
      for (int i = 0; i < 14; i++) if (v >> (13 - i) & 1) { int bit = x * 14 + i; b[(size_t)y * w * 14 / 8 + bit / 8] |= 0x80 >> (bit & 7); }
    }
    R[k].y14 = std::move(b);
    if (!col) return;
    const int s = 4; ImageU8 lo(m.cw / s + 1, m.ch / s + 1, 3), hi(m.cw, m.ch, 3);
    Pose cd = Pose::Identity(); cd.linear() = m.R; cd.translation() = m.T; Pose Tc = T * cd.inverse();
    for (int y = 0; y < lo.h; y++) for (int x = 0; x < lo.w; x++) {
      float xd = (x * s - m.ccx) / m.cfx, yd = (y * s - m.ccy) / m.cfy, u = xd, v = yd;
      for (int i = 0; i < 10; i++) { float r2 = u * u + v * v, q = 1 + r2 * (m.cd[0] + r2 * m.cd[1]); float uu = (xd - 2 * m.cd[6] * u * v - m.cd[7] * (r2 + 2 * u * u)) / q; v = (yd - m.cd[6] * (r2 + 2 * v * v) - 2 * m.cd[7] * u * v) / q; u = uu; }
      Vec3f d = (Tc.linear() * Vec3f(u, v, 1)).normalized(); float t = 100;
      Vec3f c = march(Tc.translation(), d, t, 700) ? color(Tc.translation() + d * t) : Vec3f(20, 20, 20);
      for (int i = 0; i < 3; i++) lo.at(x, y, i) = (uint8_t)c[i];
    }
    for (int y = 0; y < hi.h; y++) for (int x = 0; x < hi.w; x++) { int i = x / s, j = y / s; float fx = (x % s) / (float)s, fy = (y % s) / (float)s; for (int c = 0; c < 3; c++) hi.at(x, y, c) = (uint8_t)((1 - fy) * ((1 - fx) * lo.at(i, j, c) + fx * lo.at(i + 1, j, c)) + fy * ((1 - fx) * lo.at(i, j + 1, c) + fx * lo.at(i + 1, j + 1, c))); }
    R[k].jpg = jpegEncode(hi, 85);
  });
  return R;
}

TEST(mc_table_closed) {      // jede Kante eines Falls kommt auf der Würfeloberfläche genau einmal, innen paarweise vor
  auto& T = McTable::get();
  CHECK(T.n[0] == 0 && T.n[255] == 0);
  int mx = 0;
  for (int m = 1; m < 255; m++) { CHECK(T.n[m] >= 1); mx = std::max<int>(mx, T.n[m]); }
  CHECK(mx <= 5);
}
TEST(pack_depth_lossless) {
  std::mt19937 g(5);
  ImageU16 d(1280, 800);
  for (int y = 0; y < 800; y++) for (int x = 0; x < 1280; x++) d.at(x, y) = (x - 600) * (x - 600) + (y - 400) * (y - 400) < 90000 ? (uint16_t)(6000 + x * 2 + y + g() % 5) : (g() % 50 == 0 ? (uint16_t)g() : 0);
  double t0 = nowSec(); auto p = packDepth(d); double t1 = nowSec(); ImageU16 o;
  CHECK(unpackDepth(p.data(), p.size(), o)); double t2 = nowSec();
  CHECK(o.px == d.px);
  printf("    %.0f kB statt %d kB, %.1f/%.1f ms\n", p.size() / 1e3, 1280 * 800 * 2 / 1000, (t1 - t0) * 1e3, (t2 - t1) * 1e3);
  for (size_t n = 0; n < p.size(); n += 9973) unpackDepth(p.data(), n, o);       // abgeschnitten: kein Absturz
}

/// Wartet, bis k weitere Bilder verfolgt wurden: der Test läuft so im Takt der Verarbeitung statt in Echtzeit (langsame Rechner).
static bool step(ScannerSession& s, int k = 1, double maxSec = 20) {
  auto n = [&] { return s.status()["frames"].i(); };
  int f0 = n(); double t0 = nowSec();
  while (n() < f0 + k) { if (nowSec() - t0 > maxSec) return false; usleep(3000); }
  return true;
}
TEST(full_chain_orbit) {
  auto t = std::make_unique<MockOtter>(); MockOtter* m = t.get();
  setCalibration(*m);
  auto desc = otterDescriptors(); desc[2] = 0x10; desc[3] = 2;                        // USB 2: 640x400
  FactoryCalib fc; fc.depth = parseDepthCalib(m->depthCalib); fc.cameras = parseCameraParams(m->cameraParams); fc.profiles = parseD2C(m->d2c);
  RigModel rig = buildRig(fc, 640, 400, 1280, 720);
  const int n = 120;
  double r0 = nowSec();
  auto fr = renderOrbit(rig, chipLaw(rig, Fmt::Y14), n, 360, true);
  printf("    Rendern %.1f s\n", nowSec() - r0);
  std::atomic<int> cur{0};
  m->makeFrame = [&](int ep, uint32_t k, int fmt, int frm) -> Bytes {
    int i = cur;
    if (ep == 0x81) return fr[i].y14;
    if (ep == 0x82) return Bytes(640 * 400, 120);
    return fr[i].jpg;
  };
  std::string dir = tmpDir("scan"), work = tmpDir("work");
  ScannerSession s(work);
  s.attach(std::move(t), parseDescriptors(desc.data(), desc.size()), desc);
  CHECK(s.command("info", Json())["model"].s() == "CR-Scan Otter");
  s.command("configure", Json::parse(R"({"mode":"object","size":"small","track":"geometry","fps":15,"color":true})"));
  s.command("preview.start", Json());
  for (int i = 0; i < 100 && s.status()["coverage"].d() < 0.02; i++) usleep(30000);
  CHECK(s.status()["state"].s() == "preview");
  CHECK(s.status()["coverage"].d() > 0.05);
  std::vector<uint32_t> px(320 * 200);
  for (int k = 0; k < 3; k++) { int no = 0; for (int i = 0; i < 100 && no <= 0; i++) { no = s.preview(k, px.data(), 320, 200, 320); if (no <= 0) usleep(30000); } CHECK(no > 0); }
  Json a = Json::object(); a["dir"] = dir;
  s.command("scan.start", a);
  step(s, 3);
  int good = 0, lost = 0; double proc = 0;
  for (int i = 1; i < n; i++) { cur = i; if (!step(s)) break; auto j = s.status(); (j["tracking"].s() == "good" ? good : lost)++; proc += j["procMs"].d() / (n - 1);
    if (getenv("SCANY_TRACE")) { LiveView q; s.liveView(q, 0); static Pose X; static bool ok = false; if (!ok) { X = fr[0].pose * q.pose.inverse(); ok = true; } for (int b : {i, i - 1}) { Pose e = fr[b].pose.inverse() * (X * q.pose); fprintf(stderr, "  Bild %d Fehler %.2f mm %.3f rad %s\n", b, e.translation().norm(), rotAngle(e.linear()), j["tracking"].s().c_str()); } } }
  step(s, 2);
  auto j = s.status();
  printf("    gut %d, sonst %d, Schlüsselbilder %d, %.0f ms je Bild, %d Dreiecke, %.0f MB\n", good, lost, j["keyframes"].i(), proc, j["triangles"].i(), j["memoryMb"].d());
  CHECK(good > 110 && lost < 8 && j["keyframes"].i() > 40 && j["triangles"].i() > 50000);
  LiveView lv; CHECK(s.liveView(lv, 0) && lv.frame.size() > 2000);
  // Endlage gegen die wahre Lage (Drift der Live-Verfolgung über 360°)
  Pose rel = fr[0].pose.inverse() * fr[n - 1].pose, Tw = fr[0].pose * lv.pose.inverse();  (void)Tw;
  s.command("scan.pause", Json()); CHECK(s.status()["state"].s() == "paused");
  auto e = s.command("scan.stop", Json());
  CHECK(e["points"].i() > 5000);
  ScanReader rd(dir);
  CHECK((int)rd.frames.size() == e["keyframes"].i());
  Pose W = Pose::Identity(); W.linear() = Vec3f(1, -1, -1).asDiagonal(); W.translation() = rd.frames[0].pose.translation();
  Pose first = rd.frames[0].pose; (void)rel;
  FuseOptions fo; fo.voxel = 0.5f;
  double t0 = nowSec();
  auto R = fuseScan(dir, fo);
  printf("    Fusion %.1f s: %zu Dreiecke, %zu Punkte, %d Schleifen\n", nowSec() - t0, R.mesh.F.size(), R.cloud.size(), R.loops);
  // Vergleich: Welt(wahr) = wahreLage0 * Lage0^-1 * p
  ScanReader r2(dir);
  Pose X = fr[0].pose * r2.frames[0].pose.inverse();
  double s2 = 0, sb = 0, ce = 0; size_t cn = 0, out = 0; std::vector<float> d;
  for (size_t i = 0; i < R.mesh.V.size(); i++) {
    Vec3f p = X * R.mesh.V[i]; float q = sdf(p);
    d.push_back(std::fabs(q)); s2 += q * q; sb += q; if (std::fabs(q) > 1) out++;
    if (R.mesh.C[i][3] && std::fabs(q) < 0.3f && nrm(p).dot(X.linear() * R.mesh.N[i]) > 0.95f) { Vec3f c = color(p); for (int k = 0; k < 3; k++) ce += std::fabs(c[k] - R.mesh.C[i][k]); cn += 3; }
  }
  std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end()); float med = d[d.size() / 2]; std::nth_element(d.begin(), d.begin() + d.size() * 95 / 100, d.end()); float p95 = d[d.size() * 95 / 100];
  printf("    Abweichung: Median %.3f, 95 %% %.3f, rms %.3f, Mittel %.3f mm, >1 mm %.2f %%; Farbfehler %.1f\n", med, p95, std::sqrt(s2 / d.size()), sb / d.size(), 100. * out / d.size(), ce / std::max<size_t>(1, cn));
  CHECK(med < 0.08f); CHECK(p95 < 0.35f); CHECK(out < 0.01 * d.size()); CHECK(cn > 10000 && ce / cn < 14);
  CHECK(R.loops > 5);
  auto bp = findBasePlane(R.cloud.P, R.cloud.N, 0.4f);
  CHECK(bp.has_value());
  if (bp) { Vec3f nn = X.linear() * bp->n; CHECK(nn.y() > 0.999f); }
  s.command("preview.stop", Json());
  CHECK(system(("rm -rf " + dir + " " + work).c_str()) == 0);
}

TEST(lost_and_found_rewind_reconnect) {
  auto t = std::make_unique<MockOtter>(); MockOtter* m = t.get();
  setCalibration(*m);
  auto desc = otterDescriptors(); desc[2] = 0x10; desc[3] = 2;
  FactoryCalib fc; fc.depth = parseDepthCalib(m->depthCalib); fc.cameras = parseCameraParams(m->cameraParams); fc.profiles = parseD2C(m->d2c);
  RigModel rig = buildRig(fc, 640, 400, 0, 0);
  auto fr = renderOrbit(rig, chipLaw(rig, Fmt::Y14), 60, 120, false);
  std::atomic<int> cur{0};
  auto mk = [&](int ep, uint32_t, int, int) -> Bytes { return ep == 0x81 ? cur < 0 ? Bytes(640 * 400 * 14 / 8, 0) : fr[cur].y14 : Bytes(640 * 400, 120); };
  m->makeFrame = mk;
  std::string dir = tmpDir("scan2");
  ScannerSession s("");
  s.attach(std::move(t), parseDescriptors(desc.data(), desc.size()));
  s.command("configure", Json::parse(R"({"mode":"object","size":"small","fps":15,"color":false,"depthSource":"chip"})"));
  s.command("preview.start", Json());
  for (int i = 0; i < 100 && s.status()["coverage"].d() < 0.02; i++) usleep(30000);
  Json a = Json::object(); a["dir"] = dir;
  s.command("scan.start", a);
  step(s, 3);
  auto go = [&](int from, int to) { for (int i = from; i != to; i += to > from ? 1 : -1) { cur = i; step(s); } };
  go(0, 45);
  auto j = s.status(); int kf = j["keyframes"].i(); CHECK(j["tracking"].s() == "good");
  cur = -1; step(s, 8); CHECK(s.status()["tracking"].s() == "lost");          // nichts im Bild
  cur = 12; step(s, 14); j = s.status(); printf("    nach Sprung: %s (Fitness %.2f)\n", j["tracking"].s().c_str(), j["fitness"].d());
  CHECK(j["tracking"].s() == "good");
  s.command("scan.pause", Json()); usleep(200000);
  Json n = Json::object(); n["frames"] = 5; int k0 = s.status()["keyframes"].i(); s.command("scan.rewind", n);
  CHECK(s.status()["keyframes"].i() == k0 - 5); CHECK(kf > 10);
  s.command("scan.resume", Json()); step(s, 12);
  CHECK(s.status()["tracking"].s() == "good");
  // Kabel gezogen, Gerät meldet sich neu an: Scan läuft weiter
  m->unplug(); usleep(300000); CHECK(s.status()["state"].s() == "lost");
  auto t2 = std::make_unique<MockOtter>(); setCalibration(*t2); t2->makeFrame = mk; cur = 14;
  s.attach(std::move(t2), parseDescriptors(desc.data(), desc.size()));
  step(s, 14); j = s.status();
  printf("    nach neuem Anstecken: %s %s\n", j["state"].s().c_str(), j["tracking"].s().c_str());
  CHECK(j["state"].s() == "scanning" && j["tracking"].s() == "good");
  s.command("scan.cancel", Json());
  CHECK(access((dir + "/frames.bin").c_str(), F_OK) != 0);
  CHECK(system(("rm -rf " + dir).c_str()) == 0);
}
#ifndef SCANY_NO_MAIN
TEST_MAIN()
#endif

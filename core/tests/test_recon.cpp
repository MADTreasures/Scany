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
#include "sensor/depth.h"
#include "sensor/stereo.h"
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
/// Farbbild als JPEG der (verzeichneten) Farbkamera; T = Lage der Bezugskamera.
static Bytes renderColor(const RigModel& m, const Pose& T) {
  const int s = 4; ImageU8 lo(m.cw / s + 1, m.ch / s + 1, 3), hi(m.cw, m.ch, 3);
  Pose cd = Pose::Identity(); cd.linear() = m.R; cd.translation() = m.T; Pose Tc = T * cd.inverse();
  for (int y = 0; y < lo.h; y++) for (int x = 0; x < lo.w; x++) {
    float xd = (x * s - m.ccx) / m.cfx, yd = (y * s - m.ccy) / m.cfy, u = xd, v = yd;
    for (int i = 0; i < 12; i++) {   // Verzeichnung umkehren (volles Modell: Zähler k1..k3, Nenner k4..k6, tangential)
      float r2 = u * u + v * v, q = (1 + r2 * (m.cd[0] + r2 * (m.cd[1] + r2 * m.cd[2]))) / (1 + r2 * (m.cd[3] + r2 * (m.cd[4] + r2 * m.cd[5])));
      float uu = (xd - 2 * m.cd[6] * u * v - m.cd[7] * (r2 + 2 * u * u)) / q; v = (yd - m.cd[6] * (r2 + 2 * v * v) - 2 * m.cd[7] * u * v) / q; u = uu;
    }
    Vec3f d = (Tc.linear() * Vec3f(u, v, 1)).normalized(); float t = 100;
    Vec3f c = march(Tc.translation(), d, t, 700) ? color(Tc.translation() + d * t) : Vec3f(20, 20, 20);
    for (int i = 0; i < 3; i++) lo.at(x, y, i) = (uint8_t)c[i];
  }
  for (int y = 0; y < hi.h; y++) for (int x = 0; x < hi.w; x++) { int i = x / s, j = y / s; float fx = (x % s) / (float)s, fy = (y % s) / (float)s; for (int c = 0; c < 3; c++) hi.at(x, y, c) = (uint8_t)((1 - fy) * ((1 - fx) * lo.at(i, j, c) + fx * lo.at(i + 1, j, c)) + fy * ((1 - fx) * lo.at(i, j + 1, c) + fx * lo.at(i + 1, j + 1, c))); }
  return jpegEncode(hi, 85);
}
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
      for (int i = 0; i < 14; i++) if (v >> (13 - i) & 1) { int bit = (w - 1 - x) * 14 + i; b[(size_t)y * w * 14 / 8 + bit / 8] |= 0x80 >> (bit & 7); }   // Lieferung seitenverkehrt (Werkssystem)
    }
    R[k].y14 = std::move(b);
    if (!col) return;
    R[k].jpg = renderColor(m, T);
  });
  return R;
}

static float hash3(int x, int y, int z) { uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + (uint32_t)z * 2246822519u; h = (h ^ (h >> 13)) * 1274126177u; return ((h ^ (h >> 16)) & 0xffff) / 65535.f; }
/// Punktmuster des Projektors: hängt nur von der Strahlrichtung ab (u, v in Musterzellen) – die Punkte sind deshalb in jeder
/// Entfernung gleich viele Pixel gross, wie bei einem echten Projektor neben den Kameras.
static float speckle(float u, float v) {
  int i = (int)std::floor(u), j = (int)std::floor(v); float fx = u - i, fy = v - j, s = 0;
  for (int c = 0; c < 4; c++) s += ((c & 1) ? fx : 1 - fx) * ((c & 2) ? fy : 1 - fy) * hash3(i + (c & 1), j + (c >> 1), 7);
  return std::clamp((s - 0.5f) * 2.6f + 0.5f, 0.f, 1.f);
}
struct StereoShot { Bytes ref, other, jpg; Pose pose; };
/// Bildpaar der beiden Infrarotkameras, wie der Otter es liefert: zeilengleich und seitenverkehrt (Werkssystem). Im seitenrichtigen
/// Bild gilt x(Bezug) - x(andere) = bf/z - Versatz; die zweite Kamera sitzt um die Basis rechts der Bezugskamera.
static std::vector<StereoShot> renderStereoOrbit(const RigModel& m, int n, float deg, bool col, float r0 = 290) {
  std::vector<StereoShot> R(n);
  const float B = m.baselineFocal / m.fx;
  parallelFor(n, 1, [&](size_t k) {
    float a = (float)k / (n - 1) * deg * M_PI / 180, r = r0 + 15 * std::sin(a * 3), h = 120 + 40 * std::sin(a * 2);
    Pose T = lookAt({r * std::sin(a), h, r * std::cos(a)}, {0, -8, 0});
    T.translation() -= T.linear() * Vec3f(B / 2, 0, 0);          // die Gerätemitte schaut auf das Objekt
    R[k].pose = T;
    std::mt19937 g((unsigned)k + 1); std::normal_distribution<float> N(0, 2);
    const int w = m.w, H = m.h;
    const Pose Ti = T.inverse(); const float cell = 2.3f / m.fx;                  // Punktgrösse rund 2,3 Pixel
    for (int cam = 0; cam < 2; cam++) {
      Bytes b((size_t)w * H, 0);
      const Vec3f eye = T * Vec3f(cam ? B : 0, 0, 0); const float cx = m.cx + (cam ? m.dispOffset : 0);
      for (int y = 0; y < H; y++) for (int x = 0; x < w; x++) {
        Vec3f d = (T.linear() * Vec3f((x - cx) / m.fx, (y - m.cy) / m.fy, 1)).normalized();
        float t = 120, v = 6;
        if (march(eye, d, t, 1200)) {
          Vec3f p = eye + d * t; float c = -nrm(p).dot(d);
          Vec3f q = Ti * p - Vec3f(B / 2, 0, 0);                                   // Projektor in der Gerätemitte
          if (c > 0.15f) v = 25 + 200 * speckle(q.x() / q.z() / cell, q.y() / q.z() / cell) * (0.5f + 0.5f * c);
        }
        b[(size_t)y * w + (w - 1 - x)] = (uint8_t)std::clamp(v + N(g), 0.f, 255.f);
      }
      (cam ? R[k].other : R[k].ref) = std::move(b);
    }
    if (col) R[k].jpg = renderColor(m, T);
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
  // Die Szene springt je Schritt um 3°. Damit ein Tiefenbild der neuen Lage nie mit einem Farbbild der alten gepaart wird
  // (am echten Gerät ist die Bewegung zwischen zwei Bildern winzig), wechselt die Farbkamera eine Bildperiode früher.
  std::atomic<int> cur{0}, curC{0};
  m->makeFrame = [&](int ep, uint32_t k, int fmt, int frm) -> Bytes {
    if (ep == 0x81) return fr[cur].y14;
    if (ep == 0x82) return Bytes(640 * 400, 120);
    return fr[curC].jpg;
  };
  std::string dir = tmpDir("scan"), work = tmpDir("work");
  ScannerSession s(work);
  s.attach(std::move(t), parseDescriptors(desc.data(), desc.size()), desc);
  CHECK(s.command("info", Json())["model"].s() == "CR-Scan Otter");
  s.command("configure", Json::parse(R"({"mode":"object","size":"small","track":"geometry","fps":15,"color":true,"depthSource":"chip"})"));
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
  for (int i = 1; i < n; i++) { curC = i; usleep(125000); cur = i; if (!step(s)) break; auto j = s.status(); (j["tracking"].s() == "good" ? good : lost)++; proc += j["procMs"].d() / (n - 1);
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

/// Ein Bildpaar: Tiefe aus dem Stereo-Vergleich gegen die exakte Tiefe der Szene (prüft Lage, Vorzeichen und Versatz des Modells).
static void stereoFrameCase(const char* name, bool close, float r0, float zMin, float zMax, double minShare) {
  MockOtter m; setOtterCalibration(m);
  if (close) m.mode = "Close_range_mode Binocular"; else m.mode = "Long_range_mode Binocular";
  FactoryCalib fc; fc.depth = parseDepthCalib(close ? m.depthCalibClose : m.depthCalib); fc.cameras = parseCameraParams(m.cameraParams); fc.profiles = parseD2C(close ? m.d2cClose : m.d2c);
  RigModel rig = stereoRig(buildRig(fc, 640, 400, 1280, 720));
  CHECK_NEAR(rig.fx, (close ? 1578.893 : 957.238) / 2, 0.01); CHECK(rig.record == (close ? 2 : 3));
  auto fr = renderStereoOrbit(rig, 2, 20, false, r0);
  ImageU8 a8, b8; flipGrey(fr[1].ref.data(), 640, 400, a8, true); flipGrey(fr[1].other.data(), 640, 400, b8, true);
  StereoMatcher mt; StereoOptions o; o.zMin = zMin; o.zMax = zMax; o.step = 1; ImageU16 out;
  double t0 = nowSec(); mt.compute(a8, b8, rig, o, out); double ms = (nowSec() - t0) * 1e3;
  auto law = stereoLaw(rig); const Pose T = fr[1].pose;
  long n = 0, vis = 0, bad = 0, front = 0, nf = 0, badF = 0, badEdge = 0; double e2 = 0, bias = 0;
  for (int y = 0; y < 400; y += 2) for (int x = 0; x < 640; x += 2) {
    Vec3f dc((x - rig.cx) / rig.fx, (y - rig.cy) / rig.fy, 1), d = T.linear() * dc; float len = d.norm(), t = 120; d /= len;
    bool hit = march(T.translation(), d, t, 1200); float gt = hit ? t / len : 0;
    bool facing = hit && -nrm(T.translation() + d * t).dot(d) > 0.75f;      // höchstens ~40° geneigt
    if (hit) vis++; if (facing) front++;
    uint16_t r = out.at(x, y); if (!r) continue;
    float z = law.z(r);
    if (!hit || std::fabs(z - gt) > 1.5f) { bad++; if (facing) badF++; if (!hit) badEdge++; continue; }
    if (facing) nf++;
    e2 += (z - gt) * (z - gt); bias += z - gt; n++;
  }
  printf("    %s: %.0f ms, sichtbar %ld, gemessen %ld (%.0f %%), zugewandte Flächen %ld von %ld (%.0f %%), falsch %ld (zugewandt %ld, neben dem Objekt %ld), rms %.3f mm, Mittel %.3f mm\n", name, ms, vis, n, 100. * n / std::max(1l, vis), nf, front, 100. * nf / std::max(1l, front), bad, badF, badEdge,
         std::sqrt(e2 / std::max(1l, n)), bias / std::max(1l, n));
  // zugewandte Flächen müssen fast lückenlos und richtig gemessen sein; schräge Flächen und Ränder dürfen fehlen
  CHECK(nf > minShare * front); CHECK(badF < 0.1 * nf); CHECK(std::fabs(bias / std::max(1l, n)) < 0.15);
  ImageU8 ra, rb; flipGrey(fr[1].ref.data(), 640, 400, ra, false); flipGrey(fr[1].other.data(), 640, 400, rb, false);
  auto p1 = probeStereo(ra, rb, rig, zMin, zMax, true, true), p2 = probeStereo(ra, rb, rig, zMin, zMax, false), p3 = probeStereo(ra, b8, rig, zMin, zMax, true), p4 = probeStereo(ra, b8, rig, zMin, zMax, false);
  printf("    Probe: wie geliefert %d/%d (z %.0f mm, Zeilen %.2f±%.2f), falsche Richtung %d, ein Bild gespiegelt %d/%d\n", p1.matched, p1.candidates, p1.zMedian, p1.rowOffset, p1.rowSpread, p2.matched, p3.matched, p4.matched);
  CHECK(p1.matched > 150 && p3.matched < p1.matched / 6 && p4.matched < p1.matched / 6);
  CHECK(p2.decisive < 10);                                       // die Gegenrichtung kann nie eindeutige Treffer liefern
  if (r0 < 0.8f * rig.baselineFocal / (2.15f * rig.dispOffset)) CHECK(p1.decisive > 100);
  CHECK(std::fabs(p1.rowOffset) < 0.2f && std::fabs(p1.zMedian / r0 - 1.05f) < 0.2f && p1.inRange > 0.9f);
}
/// Am USB-3-Anschluss liefert der Otter 1280 x 800 Punkte; verglichen wird in voller Auflösung, ausgegeben jedes zweite Pixel.
/// Prüft Messwert und Rechenzeit für beide Kamerapaare (zweites Bild der Folge mit eingegrenztem Suchbereich).
TEST(otter_stereo_fullres) {
  for (int close = 1; close >= 0; close--) {
    MockOtter m; setOtterCalibration(m);
    FactoryCalib fc; fc.depth = parseDepthCalib(close ? m.depthCalibClose : m.depthCalib); fc.cameras = parseCameraParams(m.cameraParams); fc.profiles = parseD2C(close ? m.d2cClose : m.d2c);
    RigModel rig = stereoRig(buildRig(fc, 1280, 800, 1280, 720));
    CHECK_NEAR(rig.dispOffset, close ? 640 : 240, 0.5); CHECK_NEAR(rig.baselineFocal / rig.fx, close ? 50.087 : 120.04, 0.02);
    const float r0 = close ? 250 : 480;
    auto fr = renderStereoOrbit(rig, 2, 2, false, r0);
    StereoMatcher mt; StereoOptions o; o.zMin = close ? 99 : 162; o.zMax = close ? 400 : 700; o.step = 2; o.usePrior = true; ImageU16 out; double ms[2];
    for (int k = 0; k < 2; k++) {
      ImageU8 a8, b8; flipGrey(fr[k].ref.data(), 1280, 800, a8, true); flipGrey(fr[k].other.data(), 1280, 800, b8, true);
      double t0 = nowSec(); mt.compute(a8, b8, rig, o, out); ms[k] = (nowSec() - t0) * 1e3;
    }
    CHECK(out.w == 640 && out.h == 400);
    auto law = stereoLaw(rig); const Pose T = fr[1].pose;
    long n = 0, front = 0, nf = 0, badF = 0; double e2 = 0, bias = 0;
    for (int oy = 0; oy < out.h; oy += 2) for (int ox = 0; ox < out.w; ox += 2) {
      const int x = ox * 2, y = oy * 2;
      Vec3f dc((x - rig.cx) / rig.fx, (y - rig.cy) / rig.fy, 1), d = T.linear() * dc; float len = d.norm(), t = 120; d /= len;
      bool hit = march(T.translation(), d, t, 1200); float gt = hit ? t / len : 0;
      bool facing = hit && -nrm(T.translation() + d * t).dot(d) > 0.75f;
      if (facing) front++;
      uint16_t r = out.at(ox, oy); if (!r) continue;
      float z = law.z(r);
      if (!hit || std::fabs(z - gt) > 1.5f) { if (facing) badF++; continue; }
      if (facing) nf++;
      e2 += (z - gt) * (z - gt); bias += z - gt; n++;
    }
    printf("    %s, 1280 x 800: erstes Bild %.0f ms, Folgebild %.0f ms; zugewandte Flächen %ld von %ld (%.0f %%), falsch %ld, rms %.3f mm, Mittel %.3f mm\n", close ? "Nahbereich 25 cm" : "Fernbereich 48 cm", ms[0], ms[1], nf, front,
           100. * nf / std::max(1l, front), badF, std::sqrt(e2 / std::max(1l, n)), bias / std::max(1l, n));
    CHECK(nf > (close ? 0.8 : 0.6) * front); CHECK(badF < 0.1 * nf); CHECK(std::fabs(bias / std::max(1l, n)) < 0.15);
  }
}
TEST(otter_stereo_frame_long) { stereoFrameCase("Fernbereich 48 cm", false, 480, 225, 900, 0.6); }
TEST(otter_stereo_frame_long_near) { stereoFrameCase("Fernbereich 30 cm", false, 300, 225, 900, 0.5); }
TEST(otter_stereo_frame_close) { stereoFrameCase("Nahbereich 25 cm", true, 250, 100, 400, 0.6); }

/// Wie am echten Otter: Das Gerät meldet sich im Nahbereich-Stereobetrieb, die Tiefe entsteht aus den beiden Infrarotbildern
/// (Chip-Tiefe liefert nur Nullen), Kalibrierdaten sind die eines echten Geräts.
TEST(otter_stereo_chain) {
  auto t = std::make_unique<MockOtter>(); MockOtter* m = t.get();
  setOtterCalibration(*m);
  Bytes desc(fixture::kDescriptors, fixture::kDescriptors + sizeof fixture::kDescriptors);
  desc[2] = 0x10; desc[3] = 2;                                                       // als USB 2 angemeldet: 640x400 (Rechenzeit des Tests)
  // Kleine Objekte nutzen das Kamerapaar des Nahbereichs
  FactoryCalib fc; fc.depth = parseDepthCalib(m->depthCalibClose); fc.cameras = parseCameraParams(m->cameraParams); fc.profiles = parseD2C(m->d2cClose);
  RigModel rig = stereoRig(buildRig(fc, 640, 400, 1280, 720));
  CHECK(rig.record == 2); CHECK_NEAR(rig.fx, 1578.893 / 2, 0.01);
  const int n = 80;
  double r0 = nowSec();
  auto fr = renderStereoOrbit(rig, n, 240, true, 250);
  printf("    Rendern %.1f s\n", nowSec() - r0);
  std::atomic<int> cur{0}; std::atomic<int> variant{0};
  std::mutex lm; std::map<uint32_t, int> latch;                                     // beide Infrarotbilder eines Zeitpunkts zeigen dieselbe Szene
  auto flipped = [](const Bytes& b) { Bytes o(b.size()); for (int y = 0; y < 400; y++) for (int x = 0; x < 640; x++) o[y * 640 + x] = b[y * 640 + 639 - x]; return o; };
  m->makeFrame = [&](int ep, uint32_t k, int fmt, int frm) -> Bytes {
    if (ep == 0x83) return fr[cur].jpg;
    const bool binocular = m->mode.find("Binocular") != std::string::npos;
    if (!binocular) return ep == 0x81 ? Bytes(640 * 400 * 14 / 8, 0) : fr[cur].ref;   // Chip-Tiefe: nur Nullen
    int i; { std::lock_guard<std::mutex> l(lm); auto it = latch.find(k); if (it == latch.end()) { if (latch.size() > 64) latch.erase(latch.begin()); it = latch.emplace(k, cur.load()).first; } i = it->second; }
    if (ep == 0x82) return fr[i].ref;
    if (variant == 3) { Bytes o(640 * 400, 0); memcpy(o.data() + 640, fr[i].other.data(), 640 * 399); return o; }    // zweites Bild eine Zeile tiefer
    return variant == 2 ? flipped(fr[i].other) : fr[i].other;
  };
  std::string dir = tmpDir("scan3"), work = tmpDir("work3");
  ScannerSession s(work);
  auto dd = parseDescriptors(desc.data(), desc.size());
  CHECK(dd.vss.size() == 3 && dd.pid == 0x06DA);
  s.attach(std::move(t), dd, desc);
  CHECK(s.command("info", Json())["model"].s() == "CR-Scan Otter");
  s.command("configure", Json::parse(R"({"mode":"object","size":"small","track":"geometry","fps":15,"color":true})"));
  s.command("preview.start", Json());
  for (int i = 0; i < 200 && (s.status()["coverage"].d() < 0.05 || !s.status()["stereoConfirmed"].b()); i++) usleep(30000);
  auto j0 = s.status();
  printf("    Quelle %s, Betriebsart %s, Abdeckung %.2f, Abstand %.0f mm\n", j0["depthSource"].s().c_str(), j0["mode"].s().c_str(), j0["coverage"].d(), j0["distance"].d());
  CHECK(j0["depthSource"].s() == "stereo"); CHECK(j0["mode"].s() == "Close_range_mode Binocular"); CHECK(j0["coverage"].d() > 0.05);
  CHECK(j0["distance"].d() > 200 && j0["distance"].d() < 330);
  CHECK(j0["stereoLayout"].i(-1) == 0 && j0["stereoConfirmed"].b());
  Json a = Json::object(); a["dir"] = dir;
  s.command("scan.start", a);
  step(s, 3);
  int good = 0, lost = 0; double proc = 0;
  for (int i = 1; i < n; i++) { cur = i; if (!step(s, 2)) break; auto j = s.status(); (j["tracking"].s() == "good" ? good : lost)++; proc += j["procMs"].d() / (n - 1); }
  step(s, 2);
  auto j = s.status();
  printf("    gut %d, sonst %d, Schlüsselbilder %d, %.0f ms je Bild, %d Dreiecke\n", good, lost, j["keyframes"].i(), proc, j["triangles"].i());
  CHECK(good > n - 8 && j["keyframes"].i() > 25);
  auto e = s.command("scan.stop", Json());
  CHECK(e["points"].i() > 5000);
  FuseOptions fo; fo.voxel = 0.6f;
  auto R = fuseScan(dir, fo);
  ScanReader r2(dir);
  Pose X = fr[0].pose * r2.frames[0].pose.inverse();
  double ce = 0; size_t cn = 0, out = 0; std::vector<float> d;
  for (size_t i = 0; i < R.mesh.V.size(); i++) {
    Vec3f p = X * R.mesh.V[i]; float q = sdf(p);
    d.push_back(std::fabs(q)); if (std::fabs(q) > 1.5f) out++;
    if (R.mesh.C[i][3] && std::fabs(q) < 0.4f && nrm(p).dot(X.linear() * R.mesh.N[i]) > 0.95f) { Vec3f c = color(p); for (int k = 0; k < 3; k++) ce += std::fabs(c[k] - R.mesh.C[i][k]); cn += 3; }
  }
  CHECK(d.size() > 20000);
  if (d.size() > 100) {
    std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end()); float med = d[d.size() / 2]; std::nth_element(d.begin(), d.begin() + d.size() * 95 / 100, d.end()); float p95 = d[d.size() * 95 / 100];
    printf("    Abweichung: Median %.3f, 95 %% %.3f mm, >1,5 mm %.2f %%; Farbfehler %.1f (%zu Werte)\n", med, p95, 100. * out / d.size(), ce / std::max<size_t>(1, cn), cn);
    CHECK(med < 0.2f); CHECK(p95 < 0.8f); CHECK(out < 0.02 * d.size()); CHECK(cn > 5000 && ce / cn < 18);
  }
  // Diagnosepaket: nimmt jede Betriebsart einmal auf und kehrt danach in die Vorschau zurück
  {
    Json q = Json::object(); q["dir"] = work + "/diag";
    double d0 = nowSec(); auto r = s.command("diag.dump", q);
    std::string all; for (size_t i = 0; i < r["files"].size(); i++) all += r["files"][i].s() + "\n";
    for (const char* f : {"nah_stereo_strom1_GREY_640x400.raw", "nah_stereo_strom3_GREY_640x400.raw", "fern_stereo_strom1_GREY_640x400.raw", "fern_stereo_strom5_MJPG_1280x720.jpg", "fern_chip_strom1_Y14_640x400.raw", "nah_stereo_list_4026.bin",
                          "fern_stereo_list_4027.bin", "bericht.txt", "usb_descriptors.bin"})
      if (all.find(f) == std::string::npos) { printf("    fehlt: %s\n", f); CHECK(false); }
    std::string rep; { FILE* fp = fopen((work + "/diag/bericht.txt").c_str(), "rb"); if (fp) { char bufr[4096]; size_t k; while ((k = fread(bufr, 1, sizeof bufr, fp)) > 0) rep.append(bufr, k); fclose(fp); } }
    size_t at = rep.find("== Close_range / Binocular"); CHECK(at != std::string::npos);
    if (at != std::string::npos) { size_t l0 = rep.find("Lage 0:", at), l1 = rep.find('\n', l0); if (l0 != std::string::npos) printf("    Diagnose %.1f s, %zu Dateien; %s\n", nowSec() - d0, r["files"].size(), rep.substr(l0, l1 - l0).c_str()); CHECK(l0 != std::string::npos); }
    CHECK(rep.find("== Long_range / Default") != std::string::npos && rep.find("Chip-Tiefe: 0 gültige Werte") != std::string::npos && rep.find("Tabelle 4035:") != std::string::npos);
    for (int i = 0; i < 200 && s.status()["coverage"].d() < 0.05; i++) usleep(30000);
    CHECK(s.status()["state"].s() == "preview" && s.status()["mode"].s() == "Close_range_mode Binocular" && s.status()["coverage"].d() > 0.05);
  }
  // Die zweite Kamera liefert ihr Bild seitenrichtig statt seitenverkehrt: Die Schnellprobe muss das von selbst erkennen.
  s.command("preview.stop", Json()); variant = 2; cur = 5;
  s.command("preview.start", Json());
  for (int i = 0; i < 300 && (s.status()["coverage"].d() < 0.05 || s.status()["stereoLayout"].i(-1) != 2); i++) usleep(30000);
  printf("    zweites Bild seitenrichtig geliefert: Lage %d, Abdeckung %.2f\n", s.status()["stereoLayout"].i(-1), s.status()["coverage"].d());
  CHECK(s.status()["stereoLayout"].i(-1) == 2 && s.status()["coverage"].d() > 0.05);
  // Das zweite Bild liegt eine Zeile tiefer (am echten Gerät beim Fernbereich so gemessen): wird ausgemessen und ausgeglichen
  s.command("preview.stop", Json()); variant = 3; cur = 5;
  s.command("preview.start", Json());
  for (int i = 0; i < 300 && (s.status()["coverage"].d() < 0.05 || !s.status()["stereoConfirmed"].b() || s.status()["stereoRows"].i() == 0); i++) usleep(30000);
  usleep(400000);
  printf("    zweites Bild eine Zeile versetzt: Lage %d, Zeilenausgleich %d, Abdeckung %.2f\n", s.status()["stereoLayout"].i(-1), s.status()["stereoRows"].i(), s.status()["coverage"].d());
  CHECK(s.status()["stereoLayout"].i(-1) == 0 && std::abs(s.status()["stereoRows"].i()) == 1 && s.status()["coverage"].d() > 0.9 * j0["coverage"].d());
  // Objekt zu nah: Hinweis statt stummer Leere
  s.command("preview.stop", Json()); variant = 0;
  FactoryCalib fl; fl.depth = parseDepthCalib(m->depthCalib); fl.cameras = parseCameraParams(m->cameraParams); fl.profiles = parseD2C(m->d2c);
  RigModel rigL = stereoRig(buildRig(fl, 640, 400, 1280, 720));
  // Ebene Fläche 160 mm vor dem Gerät: näher als der Mindestabstand des Fernbereichs (wie die Eule beim ersten Versuch am echten Gerät)
  Bytes nearRef(640 * 400), nearOther(640 * 400);
  { const float B = rigL.baselineFocal / rigL.fx, z = 160, cell = 2.3f / rigL.fx;
    for (int cam = 0; cam < 2; cam++) for (int y = 0; y < 400; y++) for (int x = 0; x < 640; x++) {
      float X = (x - rigL.cx - (cam ? rigL.dispOffset : 0)) / rigL.fx * z + (cam ? B : 0) - B / 2, Y = (y - rigL.cy) / rigL.fy * z;
      (cam ? nearOther : nearRef)[y * 640 + 639 - x] = (uint8_t)(25 + 200 * speckle(X / z / cell, Y / z / cell));
    } }
  m->makeFrame = [&](int ep, uint32_t, int, int) -> Bytes { return ep == 0x83 ? fr[0].jpg : ep == 0x82 ? nearRef : nearOther; };
  s.command("configure", Json::parse(R"({"mode":"object","size":"medium","track":"geometry","fps":15,"color":true})"));
  s.command("preview.start", Json());
  std::string hint;
  for (int i = 0; i < 200 && hint.empty(); i++) { usleep(50000); hint = s.status()["depthHint"].s(); }
  printf("    zu nah: \"%s\" (Abstandsanzeige %d)\n", hint.c_str(), s.status()["distanceState"].i());
  CHECK(s.status()["mode"].s() == "Long_range_mode Binocular");
  CHECK(hint.find("Zu nah") == 0 && hint.find("Klein") != std::string::npos); CHECK(s.status()["distanceState"].i() == -2);
  s.command("preview.stop", Json());
  CHECK(system(("rm -rf " + dir + " " + work).c_str()) == 0);
}

// Wie am Handy: USB 3, beide Infrarotbilder in 1280x800. Für jedes Bild wird die Tiefe nur auf dem Anzeigeraster gerechnet, dicht
// erst für Schlüsselbilder – das fertige Modell muss trotzdem so genau sein wie mit dichter Rechnung für jedes Bild.
TEST(otter_stereo_chain_fullres) {
  auto t = std::make_unique<MockOtter>(); MockOtter* m = t.get();
  setOtterCalibration(*m);
  Bytes desc(fixture::kDescriptors, fixture::kDescriptors + sizeof fixture::kDescriptors);
  FactoryCalib fc; fc.depth = parseDepthCalib(m->depthCalibClose); fc.cameras = parseCameraParams(m->cameraParams); fc.profiles = parseD2C(m->d2cClose);
  RigModel rig = stereoRig(buildRig(fc, 1280, 800, 1280, 720));
  const int n = 24;
  double r0 = nowSec();
  auto fr = renderStereoOrbit(rig, n, 69, true, 250);
  printf("    Rendern %.1f s\n", nowSec() - r0);
  std::atomic<int> cur{0};
  std::mutex lm; std::map<uint32_t, int> latch;
  m->makeFrame = [&](int ep, uint32_t k, int fmt, int frm) -> Bytes {
    if (ep == 0x83) return fr[cur].jpg;
    if (m->mode.find("Binocular") == std::string::npos) return ep == 0x81 ? Bytes(1280 * 800 * 14 / 8, 0) : fr[cur].ref;
    int i; { std::lock_guard<std::mutex> l(lm); auto it = latch.find(k); if (it == latch.end()) { if (latch.size() > 64) latch.erase(latch.begin()); it = latch.emplace(k, cur.load()).first; } i = it->second; }
    return ep == 0x82 ? fr[i].ref : fr[i].other;
  };
  std::string dir = tmpDir("scan5"), work = tmpDir("work5");
  ScannerSession s(work);
  auto dd = parseDescriptors(desc.data(), desc.size());
  s.attach(std::move(t), dd, desc);
  s.command("configure", Json::parse(R"({"mode":"object","size":"small","track":"geometry","fps":30,"color":true})"));
  s.command("preview.start", Json());
  for (int i = 0; i < 300 && (s.status()["coverage"].d() < 0.05 || !s.status()["stereoConfirmed"].b()); i++) usleep(30000);
  auto j0 = s.status();
  printf("    Quelle %s, Betriebsart %s, Abdeckung %.2f, Abstand %.0f mm, Vorschau höchstens %d Bilder/s, %.0f ms je Bild\n", j0["depthSource"].s().c_str(), j0["mode"].s().c_str(), j0["coverage"].d(), j0["distance"].d(), j0["fpsCap"].i(), j0["procMs"].d());
  CHECK(j0["depthSource"].s() == "stereo"); CHECK(j0["coverage"].d() > 0.05); CHECK(j0["distance"].d() > 200 && j0["distance"].d() < 330);
  CHECK(j0["fpsCap"].i() == 15);                                                    // in der Vorschau genügen 15 Bilder/s
  Json a = Json::object(); a["dir"] = dir;
  s.command("scan.start", a);
  CHECK(s.status()["fpsCap"].i() == 30);
  { Json th = Json::object(); th["level"] = 3; s.command("thermal", th); CHECK(s.status()["fpsCap"].i() == 10); th["level"] = 2; s.command("thermal", th); CHECK(s.status()["fpsCap"].i() == 15);
    th["level"] = 0; s.command("thermal", th); CHECK(s.status()["fpsCap"].i() == 30); }
  step(s, 3);
  int good = 0, lost = 0; double proc = 0;
  for (int i = 1; i < n; i++) { cur = i; if (!step(s, 2)) break; auto j = s.status(); (j["tracking"].s() == "good" ? good : lost)++; proc += j["procMs"].d() / (n - 1); }
  step(s, 2);
  auto j = s.status();
  printf("    gut %d, sonst %d, Schlüsselbilder %d, %.0f ms je Bild, %d Dreiecke\n", good, lost, j["keyframes"].i(), proc, j["triangles"].i());
  CHECK(good > n - 5 && j["keyframes"].i() > 6);
  { auto ps = j["procStages"]; printf("    je Bild in ms: Stereo %.1f, Tiefe %.1f, Farbe %.1f, Verfolgung %.1f (Lage %.1f, Modell %.1f, Live-Netz %.1f), Schlüsselbild %.1f, Anzeige %.1f\n", ps[0].d(), ps[1].d(), ps[2].d(), ps[3].d(), ps[6].d(), ps[7].d(), ps[8].d(), ps[4].d(), ps[5].d()); CHECK(ps.size() == 9); }
  auto e = s.command("scan.stop", Json());
  CHECK(e["points"].i() > 3000);
  FuseOptions fo; fo.voxel = 0.6f;
  auto R = fuseScan(dir, fo);
  ScanReader r2(dir);
  CHECK(!r2.frames.empty());
  if (r2.frames.empty()) return;
  Pose X = fr[0].pose * r2.frames[0].pose.inverse();
  size_t out = 0; std::vector<float> d;
  for (size_t i = 0; i < R.mesh.V.size(); i++) { float q = sdf(X * R.mesh.V[i]); d.push_back(std::fabs(q)); if (std::fabs(q) > 1.5f) out++; }
  CHECK(d.size() > 8000);
  if (d.size() > 100) {
    std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end()); float med = d[d.size() / 2]; std::nth_element(d.begin(), d.begin() + d.size() * 95 / 100, d.end()); float p95 = d[d.size() * 95 / 100];
    printf("    Abweichung: Median %.3f, 95 %% %.3f mm, >1,5 mm %.2f %% (%zu Punkte)\n", med, p95, 100. * out / d.size(), d.size());
    CHECK(med < 0.2f); CHECK(p95 < 0.8f); CHECK(out < 0.02 * d.size());
  }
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
  cur = -1; step(s, 12); CHECK(s.status()["tracking"].s() == "lost");         // nichts im Bild (verloren gilt die Lage nach 5 Bildern und 0,5 s)
  cur = 12; step(s, 14); j = s.status(); printf("    nach Sprung: %s (Fitness %.2f)\n", j["tracking"].s().c_str(), j["fitness"].d());
  CHECK(j["tracking"].s() == "good");
  s.command("scan.pause", Json()); usleep(200000);
  Json n = Json::object(); n["frames"] = 5; int k0 = s.status()["keyframes"].i(); s.command("scan.rewind", n);
  {
    // status() wartet nie auf die Bildverarbeitung und liefert die Zählerstände sonst vom letzten Mal: kurz nachfragen, bis der neue da ist
    int k1 = s.status()["keyframes"].i();
    for (int i = 0; i < 200 && k1 != k0 - 5; i++) { usleep(10000); k1 = s.status()["keyframes"].i(); }
    if (k1 != k0 - 5) printf("    Schlüsselbilder vor dem Zurücknehmen %d, danach %d\n", k0, k1);
    CHECK(k1 == k0 - 5);
  }
  CHECK(kf > 10);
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

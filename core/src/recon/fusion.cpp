#include "recon/fusion.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <random>

#include "base/log.h"
#include "base/parallel.h"
#include "io/mesh_io.h"
#include "recon/tracker.h"
#include "reg/registration.h"
#include "sensor/camera.h"
#include "sensor/depth.h"

namespace scany {
namespace {

ModelView viewOf(const TrackFrame& f) {     // Bild als Modell im eigenen Kamerasystem
  ModelView m;
  m.cam = f.cam[0]; m.w = f.z[0].w; m.h = f.z[0].h;
  m.v = Image<Vec3f>(m.w, m.h, 1, Vec3f(0, 0, 0)); m.n = f.n[0]; m.gray = ImageU8(m.w, m.h);
  for (int y = 0; y < m.h; y++) for (int x = 0; x < m.w; x++) if (float z = f.z[0].at(x, y); z > 0) m.v.at(x, y) = m.cam.backproject((float)x, (float)y, z); else m.n.at(x, y).setZero();
  m.hits = f.valid;
  return m;
}
}  // namespace

FuseResult fuseScan(const std::string& dir, const FuseOptions& o, const Progress& prog) {
  ScanReader rd(dir);
  const int N = (int)rd.frames.size();
  if (!N) throw Error("Der Scan enthält keine Bilder");
  const RigModel& rig = rd.rig;
  const DepthLaw law = rd.law;
  const float zMin = rd.meta["zMin"].f(100), zMax = rd.meta["zMax"].f(1500);
  const bool useColor = o.color && rig.hasColor;
  int div = rig.w >= 1000 ? 4 : rig.w >= 500 ? 2 : 1;
  const RigModel cam0 = rig.scaled(1.f / div);
  std::vector<Pose> pose(N);
  for (int i = 0; i < N; i++) pose[i] = rd.frames[i].pose;
  FuseResult R;
  R.frames = N;

  // 1) verkleinerte Tiefenbilder
  std::vector<ImageF> small(N);
  std::atomic<int> cnt{0};
  report(prog, 0, "Schlüsselbilder laden");
  parallelFor(N, 1, [&](size_t i) {
    FrameData fd;
    if (!rd.read(rd.frames[i], fd, true, false) || fd.raw.w != rig.w) return;
    ImageF z = ImageF();
    if (div == 1) downsampleDepth(fd.raw, law, 1, small[i]);
    else { downsampleDepth(fd.raw, law, 2, z); if (div == 4) halveDepth(z, small[i]); else small[i] = std::move(z); }
    report(prog, 0.1f * ++cnt / N, "Schlüsselbilder laden");
  });
  std::vector<uint8_t> alive(N);
  int nAlive = 0;
  for (int i = 0; i < N; i++) nAlive += alive[i] = !small[i].empty();
  if (!nAlive) throw Error("Die Scandaten sind nicht lesbar");

  if (o.optimize && N > 2) {
    // 2) Kanten: Nachbarn und Schleifen (gleiche Stelle aus ähnlicher Richtung, später erneut gesehen)
    std::vector<std::vector<int>> partner(N);
    for (int i = 1; i < N; i++) {
      if (!alive[i]) continue;
      partner[i].push_back(i - 1);
      if (i > 2) partner[i].push_back(i - 2);
      Vec3f ci = pose[i] * Vec3f(0, 0, rd.frames[i].centerZ);
      std::vector<std::pair<float, int>> c;
      for (int j = 0; j < i - 6; j++) {
        if (!alive[j]) continue;
        float a = std::acos(std::clamp(pose[i].linear().col(2).dot(pose[j].linear().col(2)), -1.f, 1.f));
        float d = (pose[j] * Vec3f(0, 0, rd.frames[j].centerZ) - ci).norm() / std::max(80.f, rd.frames[i].centerZ);
        if (a < 0.7f && d < 0.45f) c.push_back({a + d, j});
      }
      std::sort(c.begin(), c.end());
      std::vector<int> pick;
      for (auto& q : c) { bool apart = true; for (int k : pick) apart &= std::abs(k - q.second) > std::max(5, N / 40); if (apart) pick.push_back(q.second); if (pick.size() >= 3) break; }
      partner[i].insert(partner[i].end(), pick.begin(), pick.end());
    }
    std::vector<std::vector<PoseEdge>> E(N);
    cnt = 0;
    std::atomic<int> loops{0};
    parallelFor(N, 1, [&](size_t i) {
      if (alive[i] && !partner[i].empty()) {
        TrackFrame tf;
        tf.build(small[i], cam0, nullptr);
        for (int j : partner[i]) {
          if (!alive[j]) continue;
          TrackFrame tj;
          tj.build(small[j], cam0, nullptr);
          ModelView mv = viewOf(tj);
          Pose init = pose[j].inverse() * pose[i];
          TrackOptions to;
          bool loop = (int)i - j > 6;
          to.maxDist = std::max(4.f, (loop ? 0.03f : 0.015f) * rd.frames[i].centerZ);
          TrackResult r = trackFrame(tf, mv, init, to);
          Pose dev = init.inverse() * r.pose;
          float shift = (dev * Vec3f(0, 0, rd.frames[i].centerZ) - Vec3f(0, 0, rd.frames[i].centerZ)).norm() / std::max(80.f, rd.frames[i].centerZ);
          bool good = r.converged && r.fitness > (loop ? 0.7f : 0.6f) && r.overlap > (loop ? 0.35f : 0.3f) && r.rmse < 0.6f + 0.0025f * rd.frames[i].centerZ && shift < (loop ? 0.12f : 0.03f) && r.weakest > 0.0015f;
          if (good) { E[i].push_back({j, (int)i, r.pose, r.fitness * r.fitness * std::min(1.f, r.weakest / 0.03f + 0.2f), loop}); loops += loop; }
          if (!loop) E[i].push_back({j, (int)i, init, good ? 0.3f : 0.6f, false});       // Live-Verfolgung als Rückhalt
        }
      } else if (i) E[i].push_back({(int)i - 1, (int)i, pose[i - 1].inverse() * pose[i], 0.5f, false});
      report(prog, 0.1f + 0.3f * ++cnt / N, "Aufnahmen gegenseitig ausrichten");
    });
    std::vector<PoseEdge> all;
    for (auto& e : E) all.insert(all.end(), e.begin(), e.end());
    R.loops = loops;
    report(prog, 0.4f, "Lagen optimieren");
    if (!all.empty()) optimizePoseGraph(pose, all, 40);
  }

  // Grobes Volumen: Oberfläche abschätzen, Lagen gegen das Gesamtmodell verfeinern
  float fine = o.voxel > 0 ? o.voxel : rd.meta["voxel"].f(0.5f);
  float coarse = std::max(fine * 2, rd.meta["liveVoxel"].f(fine * 2));
  double area = 0;
  for (int pass = 0; pass < (o.optimize && N > 2 ? 2 : 1); pass++) {
    TsdfVolume cv(coarse, std::max(coarse * 3, 1.5f));
    for (int i = 0; i < N; i++) {
      if (!alive[i]) continue;
      Image<Vec3f> n;
      depthNormals(small[i], cam0, n);
      IntegrateInput in; in.z = &small[i]; in.n = &n; in.cam = &cam0; in.worldFromCam = pose[i]; in.maxWeight = 2000;
      cv.integrate(in, 260000);
      if (i % 8 == 0) report(prog, 0.42f + 0.04f * pass + 0.03f * i / N, "Gesamtmodell aufbauen");
    }
    if (!area) { PointCloud pc = cv.extractPoints(0.8f, false); area = (double)pc.size() * coarse * coarse * 0.8; }
    if (!(o.optimize && N > 2)) break;
    std::vector<Pose> np = pose;
    std::atomic<int> moved{0};
    parallelFor(N, 1, [&](size_t i) {
      if (!alive[i]) return;
      TrackFrame tf;
      tf.build(small[i], cam0, nullptr);
      ModelView mv;
      cv.raycast(cam0, pose[i], zMin * 0.8f, zMax * 1.2f, mv, 0.8f);
      TrackOptions to; to.maxDist = std::max(2.f, coarse * 3); to.coarseIterations = 4;
      TrackResult r = trackFrame(tf, mv, pose[i], to);
      float s = (r.pose * Vec3f(0, 0, rd.frames[i].centerZ) - pose[i] * Vec3f(0, 0, rd.frames[i].centerZ)).norm();
      if (r.converged && r.fitness > 0.7f && s < std::max(2.f, coarse * 3)) { np[i] = r.pose; moved++; }
    });
    // erstes Bild bleibt Bezug
    Pose fix = pose[0] * np[0].inverse();
    for (int i = 0; i < N; i++) pose[i] = fix * np[i];
    report(prog, 0.46f + 0.04f * pass, "Lagen verfeinern");
  }
  // Auflösung an Oberfläche und Speicher anpassen
  if (area > 0) {
    float vTri = (float)std::sqrt(2.2 * area / o.maxTriangles);
    if (fine < vTri) { LOGI("fuse", "Voxel %.2f -> %.2f mm (Modellgrösse)", fine, vTri); fine = vTri; }
  }
  const float trunc = std::max({fine * 3.5f, 0.9f, 0.0035f * std::max(150.f, rd.frames[N / 2].centerZ)});
  while (area > 0 && area / (64.0 * fine * fine) * (2 * trunc / (8 * fine) + 1.6) > 280000) fine *= 1.1f;
  R.voxel = fine;
  LOGI("fuse", "%d Bilder, %d Schleifen, Fläche %.0f cm², Voxel %.2f mm, Abschneideabstand %.2f mm", N, R.loops, area / 100, fine, trunc);

  // 3) feine Fusion mit voller Auflösung
  TsdfVolume vol(fine, trunc);
  ImageF z, zh; Image<Vec3f> nr; ImageU8 rgb, reg;
  const RigModel camH = rig.scaled(0.5f), camQ = rig.scaled(1.f / div);
  for (int i = 0; i < N; i++) {
    report(prog, 0.52f + 0.3f * i / N, "Fein verschmelzen");
    FrameData fd;
    if (!alive[i] || !rd.read(rd.frames[i], fd, true, useColor)) continue;
    downsampleDepth(fd.raw, law, 1, z);
    depthNormals(small[i], camQ, nr);
    IntegrateInput in; in.z = &z; in.n = &nr; in.cam = &rig; in.worldFromCam = pose[i]; in.maxWeight = 3000;
    float q = std::clamp(rd.frames[i].fitness * 1.2f, 0.3f, 1.f);
    in.weight = q;
    if (useColor && !fd.jpeg.empty()) {
      rgb = decodeColor(rig, fd.jpeg.data(), fd.jpeg.size(), 3, 1);
      if (!rgb.empty()) {
        if (rig.w >= 1000) { downsampleDepth(fd.raw, law, 2, zh); registerColor(zh, camH, rgb, reg); } else registerColor(z, rig, rgb, reg);
        in.rgb = &reg;
      }
    }
    vol.integrate(in, 300000);
  }
  float mw = o.minWeight > 0 ? o.minWeight : nAlive >= 12 ? 1.6f : nAlive >= 4 ? 0.9f : 0.3f;
  R.mesh = vol.extractMesh(mw, useColor, [&](float f, const char*) { return !prog || prog(0.82f + 0.1f * f, "Oberfläche erzeugen"); });
  R.cloud = vol.extractPoints(mw, useColor, [&](float f, const char*) { return !prog || prog(0.92f + 0.06f * f, "Punktwolke erzeugen"); });
  if (R.mesh.empty() || R.cloud.empty()) throw Error("Aus dem Scan liess sich keine Oberfläche erzeugen");
  // verbesserte Lagen für die Texturierung sichern
  for (int i = 0; i < N; i++) rd.frames[i].pose = pose[i];
  try { Json m = rd.meta; m["complete"] = true; m["optimized"] = o.optimize || m["optimized"].b(); writeScanJson(dir, m, rig, law, rd.frames); } catch (const std::exception& e) { LOGW("fuse", "Lagen nicht gespeichert: %s", e.what()); }
  report(prog, 1, "Fertig");
  return R;
}

std::optional<BasePlane> findBasePlane(const std::vector<Vec3f>& P, const std::vector<Vec3f>& N, float tol) {
  if (P.size() < 500 || N.size() != P.size()) return {};
  std::mt19937 rng(7);
  std::vector<int> s;
  size_t step = std::max<size_t>(1, P.size() / 20000);
  for (size_t i = rng() % step; i < P.size(); i += step) s.push_back((int)i);
  const int H = 1200;
  std::vector<std::pair<float, BasePlane>> best(H, {0.f, BasePlane{}});
  std::vector<uint32_t> seed(H);
  for (auto& q : seed) q = rng();
  parallelFor(H, 8, [&](size_t h) {
    // Ebene durch drei Punkte mit gleicher Normalenrichtung
    std::mt19937 g(seed[h]);
    int a = s[g() % s.size()], b = -1, c = -1;
    for (int t = 0; t < 40 && c < 0; t++) { int k = s[g() % s.size()]; if (N[k].dot(N[a]) < 0.95f || std::fabs(N[a].dot(P[k] - P[a])) > 4 * tol) continue; if (b < 0) b = k; else c = k; }
    if (c < 0) return;
    Vec3f n = (P[b] - P[a]).cross(P[c] - P[a]);
    float l = n.norm();
    if (l < 1e-3f * (P[b] - P[a]).squaredNorm() || l < 1e-6f) return;
    n /= l;
    if (n.dot(N[a]) < 0) n = -n;
    float d = -n.dot(P[a]);
    int in = 0, below = 0, rim = 0, above = 0;
    for (int k : s) { float q = n.dot(P[k]) + d; if (std::fabs(q) < tol && N[k].dot(n) > 0.8f) in++; else if (q < -3 * tol) { below++; rim += std::fabs(N[k].dot(n)) < 0.35f; } else if (q > 3 * tol) above++; }
    float share = (float)in / s.size();
    // Darunter darf nichts liegen – ausser dem Rand eines Drehtellers oder einer Platte (senkrechte Flächen). Solche
    // Ebenen zählen weniger, damit eine Tischfläche immer Vorrang hat.
    if (below > 0.02f * s.size()) { if (rim < 0.8f * below || below > 0.35f * s.size() || share < 0.2f || above < 0.05f * s.size()) return; best[h] = {0.1f * share + 0.06f, BasePlane{n, d, share}}; }
    else best[h] = {share + 0.1f, BasePlane{n, d, share}};
  });
  auto it = std::max_element(best.begin(), best.end(), [](auto& a, auto& b) { return a.first < b.first; });
  if (it->second.share < 0.08f) return {};
  BasePlane B = it->second;
  for (int r = 0; r < 3; r++) {
    Vec3d c = Vec3d::Zero(); size_t n = 0;
    std::vector<int> in;
    for (int k : s) if (std::fabs(B.n.dot(P[k]) + B.d) < tol && N[k].dot(B.n) > 0.8f) { in.push_back(k); c += P[k].cast<double>(); n++; }
    if (n < 50) return {};
    c /= (double)n;
    Mat3d C = Mat3d::Zero();
    for (int k : in) { Vec3d q = P[k].cast<double>() - c; C += q * q.transpose(); }
    Eigen::SelfAdjointEigenSolver<Mat3d> es(C);
    Vec3f v = es.eigenvectors().col(0).cast<float>();
    if (v.dot(B.n) < 0) v = -v;
    B.n = v; B.d = -(float)v.cast<double>().dot(c); B.share = (float)n / s.size();
  }
  return B;
}
}  // namespace scany

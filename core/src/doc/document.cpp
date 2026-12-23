#include "doc/document.h"

#include <sys/stat.h>
#include <unistd.h>
#include <zlib.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <map>

#include "base/log.h"
#include "base/parallel.h"
#include "cad/tools.h"
#include "geom/texture.h"
#include "io/mesh_io.h"
#include "recon/fusion.h"
#include "recon/scan_store.h"
#include "sensor/camera.h"
#include "sensor/markers.h"
#include "reg/registration.h"

namespace scany {
namespace {
Vec3f v3(const Json& j) { return {j[0].f(), j[1].f(), j[2].f()}; }
Vec3d v3d(const Json& j) { return {j[0].d(), j[1].d(), j[2].d()}; }
Eigen::Affine3f affine(const Json& j) { Eigen::Affine3f T = Eigen::Affine3f::Identity(); if (j.size() != 16) throw Error("Ungültige Matrix"); for (int i = 0; i < 12; i++) T.matrix()(i / 4, i % 4) = j[i].f(); return T; }
Json mat(const Eigen::Matrix4f& m) { Json j = Json::array(); for (int i = 0; i < 16; i++) j.push(m(i / 4, i % 4)); return j; }
Progress sub(const Progress& p, float a, float b) { if (!p) return {}; return [p, a, b](float f, const char* s) { return p(a + (b - a) * f, s); }; }
Progress stage(const Progress& p, float a, float b, const char* name) { if (!p) return {}; return [p, a, b, name](float f, const char*) { return p(a + (b - a) * f, name); }; }
MeshPtr meshPtr(Mesh m) { if (m.N.size() != m.V.size()) computeNormals(m); return std::make_shared<const Mesh>(std::move(m)); }
bool hasRealColor(const std::vector<Rgba>& c) { return !c.empty(); }
const char* typeName(cad::Type t) { static const char* n[] = {"freeform", "plane", "bore", "shaft", "sphere", "cone", "fillet", "circle", "rectangle", "edge", "slot"}; return n[std::clamp((int)t, 0, 10)]; }
cad::Type typeOf(const std::string& s) { for (int i = 0; i <= 10; i++) if (s == typeName((cad::Type)i)) return (cad::Type)i; return cad::Type::Freeform; }
Json fin(double v) { return std::isfinite(v) ? Json(v) : Json(0.0); }

/// Dreiecke entfernen, deren Umfeld in der (bearbeiteten) Punktwolke fehlt.
void maskByCloud(Mesh& m, const PointCloud& c, float dist) {
  PointIndex idx(c.P);
  std::vector<uint8_t> gone(m.V.size());
  parallelFor(m.V.size(), 512, [&](size_t i) { float d2 = 1e30f; gone[i] = idx.nearest(m.V[i], &d2) < 0 || d2 > dist * dist; });
  std::vector<uint8_t> del(m.F.size());
  size_t n = 0;
  for (size_t f = 0; f < m.F.size(); f++) n += del[f] = gone[m.F[f][0]] && gone[m.F[f][1]] && gone[m.F[f][2]];
  if (n) removeFaces(m, del);
}
/// Lageänderung für alles, was das Dokument ausser dem Netz noch hält.
void moveRest(DocState& n, const Eigen::Affine3f& T) {
  if (n.cloud) { PointCloud c = *n.cloud; transform(c, T); n.cloud = std::make_shared<const PointCloud>(std::move(c)); }
  if (n.raw) { Mesh m = *n.raw; transform(m, T); m.N.clear(); n.raw = meshPtr(std::move(m)); }
  if (n.original) { Mesh m = *n.original; transform(m, T); m.N.clear(); n.original = meshPtr(std::move(m)); }
  if (n.markers) { auto k = *n.markers; for (auto& v : k) v = T * v; n.markers = std::make_shared<const std::vector<Vec3f>>(std::move(k)); }
  n.fromScan = T * n.fromScan;
}
/// Lage „aufrecht“ für einen Scan. Wird beim ersten Mal neben der Aufzeichnung gemerkt, damit eine spätere Fusion mit
/// anderen Einstellungen genau gleich liegt (sonst wären Ausrichtungen zu anderen Scans hinfällig).
bool levelOf(const std::string& dir, const std::optional<BasePlane>& b, const PointCloud& c, Eigen::Affine3f& T) {
  const std::string file = dir + "/level.json";
  if (FILE* f = fopen(file.c_str(), "rb")) {
    char q[1024]; size_t k = fread(q, 1, sizeof q, f); fclose(f);
    try { Json m = Json::parse(std::string(q, k)); if (m.size() == 16) { for (int i = 0; i < 16; i++) T.matrix()(i / 4, i % 4) = m[i].f(); if (T.matrix().allFinite() && std::fabs(T.linear().determinant() - 1) < 1e-3f) return true; } } catch (const std::exception&) {}
  }
  T.setIdentity();
  if (b) T.linear() = Eigen::Quaternionf::FromTwoVectors(b->n, Vec3f::UnitY()).toRotationMatrix();
  BBox q; for (auto& v : c.P) q.add(T * v);
  if (c.empty()) return false;
  T.translation() = Vec3f(-q.center().x(), b ? b->d : -q.lo.y(), -q.center().z());
  Json m = Json::array(); for (int i = 0; i < 16; i++) m.push(T.matrix()(i / 4, i % 4));
  if (FILE* f = fopen(file.c_str(), "wb")) { std::string t = m.dump(); fwrite(t.data(), 1, t.size(), f); fclose(f); }
  return true;
}
float spacingOf(const PointCloud& c) {
  if (c.size() < 10) return 1;
  PointIndex idx(c.P);
  std::vector<float> d;
  std::vector<int> k; std::vector<float> d2;
  for (size_t i = 0; i < c.size(); i += std::max<size_t>(1, c.size() / 2000)) { idx.knn(c.P[i], 2, k, d2); if (d2.size() > 1) d.push_back(std::sqrt(std::max(d2[0], d2[1]))); }
  if (d.empty()) return 1;
  std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
  return std::max(1e-3f, d[d.size() / 2]);
}
}  // namespace

const Mesh& Document::needMesh() const { if (!cur_.mesh || cur_.mesh->empty()) throw Error("Zuerst ein Netz erzeugen"); return *cur_.mesh; }
std::shared_ptr<const MeshIndex> Document::index(const MeshPtr& m) {
  if (!m) return nullptr;
  std::lock_guard<std::mutex> l(idxMu_);
  for (auto& e : idx_) if (e.first == m) return e.second;
  auto keep = m;
  std::shared_ptr<const MeshIndex> p(new MeshIndex(*m), [keep](const MeshIndex* q) { delete q; });
  idx_.push_back({m, p});
  if (idx_.size() > 2) idx_.erase(idx_.begin());
  return p;
}
void Document::commit(DocState n, bool undoable) {
  std::lock_guard<std::mutex> l(mu_);
  if (undoable) {
    if (cur_.cloud || cur_.mesh) undo_.push_back(cur_);
    if (undo_.size() > 15) undo_.erase(undo_.begin());
    // Speicher begrenzen: gemeinsam genutzte Daten zählen nur einmal
    auto bytes = [&] {
      std::map<const void*, size_t> m;
      for (auto& s : undo_) {
        if (s.mesh) m[s.mesh.get()] = s.mesh->V.size() * 28 + s.mesh->F.size() * (12 + (s.mesh->UV.empty() ? 0 : 24));
        if (s.cloud) m[s.cloud.get()] = s.cloud->size() * 32;
      }
      size_t t = 0; for (auto& e : m) t += e.second;
      return t;
    };
    while (undo_.size() > 1 && bytes() > (size_t)900 << 20) undo_.erase(undo_.begin());
    redo_.clear();
  }
  cur_ = std::move(n);
  version_++;
}
void Document::setSelection(std::vector<uint8_t> s) {
  std::lock_guard<std::mutex> l(mu_);
  size_t n = cur_.mesh ? cur_.mesh->F.size() : cur_.cloud ? cur_.cloud->size() : 0;
  if (s.size() != n) return;
  cur_.sel = std::make_shared<const std::vector<uint8_t>>(std::move(s));
  version_++;
}

Json Document::info() const { DocState s = state(); return infoOf(s); }
Json Document::infoOf(const DocState& s) const {
  Json j = Json::object();
  bool hm = s.mesh && !s.mesh->empty(), hc = s.cloud && !s.cloud->empty();
  j["hasCloud"] = hc; j["hasMesh"] = hm; j["points"] = hc ? s.cloud->size() : 0;
  BBox b;
  if (hm) {
    MeshStats st;
    {
      std::lock_guard<std::mutex> l(statMu_);
      if (statOf_.lock() != s.mesh) { stat_ = meshStats(*s.mesh); statOf_ = s.mesh; }
      st = stat_;
    }
    j["vertices"] = st.vertices; j["faces"] = st.faces; j["closed"] = st.closed; j["holes"] = st.boundaryLoops; j["components"] = st.components;
    j["area"] = fin(st.area); j["volume"] = st.closed ? fin(std::fabs(st.volume)) : Json(0.0);
    b = st.box;
  } else { for (const char* k : {"vertices", "faces", "holes", "components", "area", "volume"}) j[k] = 0; j["closed"] = false; if (hc) b = bboxOf(s.cloud->P); }
  j["size"] = Json::vec(b.size(), 3); j["center"] = Json::vec(b.center(), 3);
  j["hasColor"] = hm ? hasRealColor(s.mesh->C) || s.mesh->texture : hc && hasRealColor(s.cloud->C);
  j["hasTexture"] = hm && s.mesh->texture && !s.mesh->UV.empty(); j["hasOriginal"] = s.original && !s.original->empty(); j["hasRaw"] = s.raw && !s.raw->empty();
  size_t sel = 0; if (s.sel) for (uint8_t v : *s.sel) sel += v != 0;
  j["selected"] = sel; j["features"] = s.part ? s.part->features.size() : 0; j["up"] = std::string(1, s.up);
  std::lock_guard<std::mutex> l(mu_);
  j["canUndo"] = !undo_.empty(); j["canRedo"] = !redo_.empty(); j["undoName"] = undo_.empty() ? "" : cur_.name;
  return j;
}

Json Document::run(const std::string& op, const Json& a, const Progress& p) {
  if (op == "info") return info();
  if (op == "cad.suggest") { Json j = Json::object(); j["value"] = cad::suggestDimension(a["value"].d(), a["uncertainty"].d(0.05)); return j; }
  std::lock_guard<std::mutex> l(opMu_);
  try {
    if (op == "undo" || op == "redo") {
      {
        std::lock_guard<std::mutex> q(mu_);
        auto &from = op == "undo" ? undo_ : redo_, &to = op == "undo" ? redo_ : undo_;
        if (from.empty()) throw Error(op == "undo" ? "Nichts rückgängig zu machen" : "Nichts zu wiederholen");
        to.push_back(cur_); cur_ = from.back(); from.pop_back(); version_++;
      }
      return info();
    }
    if (op == "open") { commit(load(a["path"].s(), p), false); return info(); }
    if (op == "save") { save(a["path"].s(), p); return info(); }
    if (op == "export") return doExport(a, p);
    if (op == "import") {
      std::string path = a["path"].s(), e = path.substr(path.find_last_of('.') + 1);
      for (auto& c : e) c = (char)tolower(c);
      DocState n; n.name = "Import";
      if (e == "xyz" || (e == "ply" && plyIsPointCloud(path))) {
        PointCloud c = loadPointCloud(path);
        if (c.empty()) throw Error("Die Datei enthält keine Punkte");
        if (c.N.size() != c.P.size()) estimateNormals(c, 16, nullptr, p);
        n.cloud = std::make_shared<const PointCloud>(std::move(c));
      } else {
        Mesh m = loadMesh(path, sub(p, 0, 0.7f));
        if (m.empty()) throw Error("Die Datei enthält keine Dreiecke");
        if (e == "stl") weldVertices(m, std::max(1e-6f, bboxOf(m.V).diag() * 1e-7f));
        m.N.clear();
        n.mesh = meshPtr(std::move(m)); n.original = n.mesh;
      }
      commit(std::move(n), false);
      return info();
    }
    if (op == "fuse") {
      FuseOptions o;
      o.voxel = a["voxel"].f(0); o.optimize = a["optimize"].b(true); o.color = a["color"].b(true); o.minWeight = a["minWeight"].f(0);
      auto r = fuseScan(a["dir"].s(), o, sub(p, 0, 0.93f));
      DocState n = state();
      n.name = "Fusion";
      report(p, 0.94f, "Auflagefläche suchen");
      const auto b = findBasePlane(r.cloud.P, r.cloud.N, std::max(0.3f, r.voxel));
      if (a["removeBase"].b()) {
        if (b) {
          float cut = std::max(0.8f, r.voxel * 2.5f);
          PointCloud c;
          for (size_t i = 0; i < r.cloud.size(); i++) if (b->n.dot(r.cloud.P[i]) + b->d > cut) { c.P.push_back(r.cloud.P[i]); c.N.push_back(r.cloud.N[i]); if (!r.cloud.C.empty()) c.C.push_back(r.cloud.C[i]); if (!r.cloud.conf.empty()) c.conf.push_back(r.cloud.conf[i]); }
          if (c.size() > r.cloud.size() / 50 && c.size() > 500) {
            r.cloud = std::move(c);
            cutPlane(r.mesh, b->n, b->d - cut, false);
            removeIsolatedClusters(r.cloud, r.voxel * 4, 0.02f);
            removeSmallComponents(r.mesh, 0.02f);
          }
        }
      }
      int frames = r.frames, loops = r.loops; float vx = r.voxel;
      if (r.mesh.N.size() != r.mesh.V.size()) computeNormals(r.mesh);
      n.cloud = std::make_shared<const PointCloud>(std::move(r.cloud));
      n.raw = std::make_shared<const Mesh>(std::move(r.mesh));
      n.mesh.reset(); n.part.reset(); n.sel.reset(); n.dev.reset(); n.original.reset(); n.markers.reset(); n.fromScan.setIdentity(); n.up = 'y';
      {
        ScanReader rd(a["dir"].s());      // optimierte Lagen
        MarkerMap mm; for (auto& k : rd.frames) if (!k.markers.empty()) mm.update(k.markers, k.pose);
        auto k = mm.points(3);
        if (!k.empty()) n.markers = std::make_shared<const std::vector<Vec3f>>(std::move(k));
      }
      // Aufrecht stellen: Auflagefläche = Boden (y = 0), Objekt über dem Ursprung
      Eigen::Affine3f level;
      if (levelOf(a["dir"].s(), b, *n.cloud, level)) moveRest(n, level);
      commit(std::move(n));
      Json j = info(); j["voxel"] = vx; j["frames"] = frames; j["loops"] = loops; j["markers"] = cur_.markers ? cur_.markers->size() : 0;
      return j;
    }
    if (op.rfind("cloud.", 0) == 0) return doCloud(op, a, p);
    if (op.rfind("mesh.", 0) == 0 || op.rfind("texture.", 0) == 0 || op.rfind("color.", 0) == 0 || op == "transform") return doMesh(op, a, p);
    if (op.rfind("select.", 0) == 0) return doSelect(op);
    if (op.rfind("cad.", 0) == 0) return doCad(op, a, p);
    if (op.rfind("measure.", 0) == 0) return doMeasure(op, a, p);
    if (op.rfind("print.", 0) == 0) return doPrint(op, a, p);
    if (op == "compare.run") {
      const Mesh& m = needMesh();
      DocState n = state();
      if (!n.original || n.original->empty()) throw Error("Kein Originalscan gemerkt");
      float md = a["maxDist"].f(2);
      auto d = deviation(m, *n.original, md, p);
      auto s = deviationStats(d, 41, md);
      n.dev = std::make_shared<const std::vector<float>>(std::move(d));
      commit(n, false);
      Json j = Json::object();
      j["mean"] = fin(s.mean); j["meanAbs"] = fin(s.meanAbs); j["rms"] = fin(s.rms); j["maxPos"] = fin(s.maxPos); j["maxNeg"] = fin(s.maxNeg); j["p95"] = fin(s.p95); j["count"] = s.count;
      Json h = Json::array(); for (int v : s.histogram) h.push(v); j["histogram"] = h; j["histLo"] = s.histLo; j["histHi"] = s.histHi;
      return j;
    }
    if (op == "compare.clear") { DocState n = state(); n.dev.reset(); commit(n, false); return info(); }
  } catch (const std::bad_alloc&) { throw Error("Zu wenig Arbeitsspeicher für diesen Schritt. Bitte vorher vereinfachen."); }
  throw Error("Unbekannte Operation: " + op);
}

Json Document::doCloud(const std::string& op, const Json& a, const Progress& p) {
  DocState n = state();
  if (!n.cloud || n.cloud->empty()) throw Error("Keine Punktwolke vorhanden");
  PointCloud c = *n.cloud;
  int removed = -1;
  if (op == "cloud.outliers") { removed = removeOutliers(c, a["k"].i(16), a["std"].f(1.5f), p); n.name = "Ausreisser entfernen"; }
  else if (op == "cloud.clusters") { float d = a["dist"].f(0); if (d <= 0) d = spacingOf(c) * 4; removed = removeIsolatedClusters(c, d, a["minFraction"].f(0.02f)); n.name = "Isolierte Punkte entfernen"; }
  else if (op == "cloud.simplify") { float v = a["voxel"].f(1); if (v <= 0) throw Error("Punktabstand muss grösser als 0 sein"); voxelDownsample(c, v); n.name = "Punktwolke vereinfachen"; }
  else if (op == "cloud.smooth") { float r = a["radius"].f(0); if (r <= 0) r = spacingOf(c) * 3; smoothMls(c, r, p); n.name = "Punktwolke glätten"; }
  else if (op == "cloud.normals") { estimateNormals(c, 16, nullptr, p); n.name = "Normalen berechnen"; }
  else throw Error("Unbekannte Operation: " + op);
  if (c.empty()) throw Error("Es würden alle Punkte entfernt – Einstellung abschwächen");
  n.cloud = std::make_shared<const PointCloud>(std::move(c));
  if (!n.mesh) n.sel.reset();
  commit(std::move(n));
  Json j = info(); if (removed >= 0) j["removed"] = removed;
  return j;
}

void textureFromScan(Mesh& M, const Eigen::Affine3f& fromScan, const std::string& dir, int size, bool correction, const Progress& p) {
  ScanReader rd(dir);
  if (!rd.rig.hasColor) throw Error("Dieser Scan wurde ohne Farbe aufgenommen");
  // Farbkamera als entzerrte Lochkamera; höchstens 90 Ansichten, die schärfsten je Abschnitt
  const RigModel& g = rd.rig;
  const int N = (int)rd.frames.size(), want = std::min(N, 90);
  std::vector<int> use;
  for (int k = 0; k < want; k++) { int a = (int)((int64_t)k * N / want), b = std::max(a + 1, (int)((int64_t)(k + 1) * N / want)), best = a; for (int i = a; i < b; i++) if (rd.frames[i].sharp > rd.frames[best].sharp) best = i; use.push_back(best); }
  Pose colorFromDepth = Pose::Identity(); colorFromDepth.linear() = g.R; colorFromDepth.translation() = g.T;
  std::vector<TextureViewInfo> views;
  for (int i : use) { TextureViewInfo v; v.w = g.cw; v.h = g.ch; v.fx = g.cfx; v.fy = g.cfy; v.cx = g.ccx; v.cy = g.ccy; v.camFromModel = colorFromDepth * rd.frames[i].pose.inverse(); v.sharpness = rd.frames[i].sharp; views.push_back(v); }
  auto load = [&](int k) {
    FrameData fd;
    if (!rd.read(rd.frames[use[k]], fd, false, true) || fd.jpeg.empty()) return ImageU8();
    ImageU8 src = decodeColor(g, fd.jpeg.data(), fd.jpeg.size(), 3, 1);
    if (src.empty() || src.w != g.cw || src.h != g.ch) return ImageU8();
    ImageU8 out(g.cw, g.ch, 3);
    parallelFor(out.h, 16, [&](size_t yy) {
      for (int x = 0; x < out.w; x++) {
        float X = (x - g.ccx) / g.cfx, Y = ((float)yy - g.ccy) / g.cfy, r2 = X * X + Y * Y;
        float rad = (1 + r2 * (g.cd[0] + r2 * (g.cd[1] + r2 * g.cd[2]))) / (1 + r2 * (g.cd[3] + r2 * (g.cd[4] + r2 * g.cd[5])));
        float u = (X * rad + 2 * g.cd[6] * X * Y + g.cd[7] * (r2 + 2 * X * X)) * g.cfx + g.ccx, v = (Y * rad + g.cd[6] * (r2 + 2 * Y * Y) + 2 * g.cd[7] * X * Y) * g.cfy + g.ccy;
        int i = std::clamp((int)std::floor(u), 0, src.w - 2), j = std::clamp((int)std::floor(v), 0, src.h - 2);
        float a = std::clamp(u - i, 0.f, 1.f), b = std::clamp(v - j, 0.f, 1.f);
        const uint8_t *q = src.row(j) + 3 * i, *r = q + 3 * src.w;
        uint8_t* o = out.row((int)yy) + 3 * x;
        for (int c = 0; c < 3; c++) o[c] = (uint8_t)((1 - b) * ((1 - a) * q[c] + a * q[c + 3]) + b * ((1 - a) * r[c] + a * r[c + 3]) + .5f);
      }
    });
    return out;
  };
  TextureOptions o; o.maxSize = std::clamp(size, 1024, 8192); o.colorCorrection = correction;
  if (fromScan.isApprox(Eigen::Affine3f::Identity())) { textureMesh(M, views, load, o, p); return; }
  Mesh m = M;                         // im Koordinatensystem des Scans texturieren, Ergebnis übernehmen
  transform(m, fromScan.inverse()); computeNormals(m);
  textureMesh(m, views, load, o, p);
  M.UV = std::move(m.UV); M.texture = std::move(m.texture);
  if (m.C.size() == M.V.size()) M.C = std::move(m.C);
}

Json Document::doMesh(const std::string& op, const Json& a, const Progress& p) {
  DocState n = state();
  auto done = [&](Mesh m, const char* name, bool keepSel = false) {
    if (m.empty()) throw Error("Es bliebe nichts übrig – Einstellung abschwächen");
    m.tag.clear();
    computeNormals(m);
    n.mesh = meshPtr(std::move(m)); n.part.reset(); n.dev.reset(); if (!keepSel) n.sel.reset(); n.name = name;
    commit(n);
    return info();
  };
  if (op == "transform") {
    auto T = affine(a["matrix"]);
    if (n.mesh) { Mesh m = *n.mesh; transform(m, T); m.tag.clear(); computeNormals(m); n.mesh = meshPtr(std::move(m)); }
    moveRest(n, T);
    n.part.reset(); n.dev.reset(); n.name = "Lage ändern";
    commit(n);
    return info();
  }
  if (op == "mesh.create") {
    if (!n.cloud || n.cloud->empty()) throw Error("Zuerst den Scan zu einer Punktwolke verarbeiten");
    std::string method = a["method"].s("tsdf");
    Mesh m;
    if (method == "tsdf" && n.raw && !n.raw->empty()) {
      report(p, 0.05f, "Netz erzeugen");
      m = *n.raw;
      maskByCloud(m, *n.cloud, spacingOf(*n.cloud) * 2.5f);
      report(p, 0.3f, "Netz reparieren");
      repairMesh(m, stage(p, 0.3f, 0.6f, "Netz reparieren"));
    } else {
      PoissonOptions o; o.depth = std::clamp(a["depth"].i(9), 6, 11); o.trim = a["trim"].f(6); o.color = !n.cloud->C.empty();
      if (method == "tsdf") o.trim = 7;
      if (n.cloud->N.size() != n.cloud->P.size()) { PointCloud c = *n.cloud; estimateNormals(c, 16, nullptr, sub(p, 0, 0.1f)); m = poissonMesh(c, o, stage(p, 0.1f, 0.7f, "Oberfläche berechnen")); }
      else m = poissonMesh(*n.cloud, o, stage(p, 0, 0.7f, "Oberfläche berechnen"));
      repairMesh(m, stage(p, 0.7f, 0.8f, "Netz reparieren"));
    }
    int faces = a["faces"].i(0);
    if (faces > 0 && (size_t)faces < m.F.size()) decimate(m, faces, 0, stage(p, 0.8f, 1, "Vereinfachen"));
    return done(std::move(m), "Netz erzeugen");
  }
  if (op == "mesh.fromCloudOneTap") {
    if (!n.cloud || n.cloud->empty()) throw Error("Zuerst den Scan zu einer Punktwolke verarbeiten");
    int q = std::clamp(a["quality"].i(1), 0, 2);
    PointCloud c = *n.cloud;
    float sp = spacingOf(c);
    report(p, 0.02f, "Ausreisser entfernen");
    removeOutliers(c, 16, 2.0f, stage(p, 0.02f, 0.1f, "Ausreisser entfernen"));
    removeIsolatedClusters(c, sp * 5, 0.02f);
    if (c.size() < 100) throw Error("Zu wenige Punkte für ein Netz");
    Mesh m;
    if (n.raw && !n.raw->empty()) { m = *n.raw; maskByCloud(m, c, sp * 2.5f); }
    else { PoissonOptions o; o.depth = 8 + q; o.trim = 7; if (c.N.size() != c.P.size()) estimateNormals(c, 16); m = poissonMesh(c, o, stage(p, 0.1f, 0.3f, "Oberfläche berechnen")); }
    repairMesh(m, stage(p, 0.3f, 0.38f, "Netz reparieren"));
    removeSmallComponents(m, 0.02f);
    if (m.empty()) throw Error("Aus den Punkten liess sich kein Netz erzeugen");
    size_t target = q == 0 ? 250000 : q == 1 ? 700000 : 1800000;
    if (m.F.size() > target * 3) decimate(m, target * 3, 0, stage(p, 0.38f, 0.48f, "Vereinfachen"));
    smoothBilateral(m, q == 2 ? 3 : 4, q == 2 ? 0.3f : 0.4f, nullptr, stage(p, 0.48f, 0.58f, "Glätten"));
    removeSpikes(m, 0.5f);
    if (m.F.size() > target) decimate(m, target, 0, stage(p, 0.58f, 0.68f, "Vereinfachen"));
    // kleine und mittlere Löcher schliessen; die grosse Öffnung (Standfläche) bleibt der Entscheidung des Benutzers überlassen
    fillHoles(m, 0.35f * bboxOf(m.V).diag(), HoleFill::Smooth, stage(p, 0.68f, 0.75f, "Löcher schliessen"));
    repairMesh(m);
    std::string dir = a["dir"].s();
    bool tex = false;
    if (!dir.empty()) {
      try { textureFromScan(m, n.fromScan, dir, q == 2 ? 8192 : 4096, true, stage(p, 0.75f, 0.98f, "Textur erzeugen")); tex = true; }
      catch (const Error& e) { LOGW("doc", "Textur: %s", e.what()); }
    }
    n.cloud = std::make_shared<const PointCloud>(std::move(c));
    Json j = done(std::move(m), "Ein-Klick-Verarbeitung");
    j["textured"] = tex;
    return j;
  }
  if (op == "mesh.setOriginal") { needMesh(); n.original = n.mesh; n.dev.reset(); commit(n, false); return info(); }
  if (op == "mesh.removeBase") {
    const std::vector<Vec3f>& P = n.mesh ? n.mesh->V : n.cloud ? n.cloud->P : throw Error("Nichts geladen");
    const std::vector<Vec3f>& N = n.mesh ? n.mesh->N : n.cloud->N;
    BBox bb = bboxOf(P);
    auto b = findBasePlane(P, N, std::max(0.3f, bb.diag() * 0.002f));
    if (!b) throw Error("Keine Auflagefläche erkannt");
    float cut = std::max(0.8f, bb.diag() * 0.004f);
    size_t before = n.mesh ? n.mesh->F.size() : n.cloud->size(), after = before;
    n.name = "Boden entfernen";
    if (n.cloud) {
      PointCloud c;
      for (size_t i = 0; i < n.cloud->size(); i++) if (b->n.dot(n.cloud->P[i]) + b->d > cut) { c.P.push_back(n.cloud->P[i]); if (!n.cloud->N.empty()) c.N.push_back(n.cloud->N[i]); if (!n.cloud->C.empty()) c.C.push_back(n.cloud->C[i]); if (!n.cloud->conf.empty()) c.conf.push_back(n.cloud->conf[i]); }
      if (c.empty()) throw Error("Über der Auflagefläche liegt nichts");
      n.cloud = std::make_shared<const PointCloud>(std::move(c));
      after = n.cloud->size();
    }
    if (n.raw) { Mesh m = *n.raw; cutPlane(m, b->n, b->d - cut, false); if (m.empty()) n.raw.reset(); else n.raw = meshPtr(std::move(m)); }
    if (n.mesh) {
      Mesh m = *n.mesh;
      cutPlane(m, b->n, b->d - cut, false);
      removeSmallComponents(m, 0.02f);
      after = m.F.size();
      Json j = done(std::move(m), "Boden entfernen");
      j["removed"] = before > after ? before - after : 0;
      return j;
    }
    n.sel.reset();
    commit(n);
    Json j = info(); j["removed"] = before - after;
    return j;
  }
  if (op == "color.adjust" || op == "color.fromTexture" || op == "color.clear") {
    ColorAdjust c; c.brightness = a["brightness"].f(0); c.contrast = a["contrast"].f(1); c.saturation = a["saturation"].f(1); c.temperature = a["temperature"].f(0); c.gamma = std::max(0.05f, a["gamma"].f(1));
    if (n.mesh) {
      Mesh m = *n.mesh;
      if (op == "color.adjust") { if (m.texture) m.texture = std::make_shared<ImageU8>(*m.texture); adjustColors(m, c); }
      else if (op == "color.fromTexture") { if (!m.texture || m.UV.empty()) throw Error("Keine Textur vorhanden"); textureToVertexColors(m); m.UV.clear(); m.texture.reset(); }
      else { m.C.clear(); m.UV.clear(); m.texture.reset(); }
      auto np = meshPtr(std::move(m));
      if (n.part) { auto q = std::make_shared<cad::Part>(*n.part); q->mesh = *np; n.part = q; n.mesh = MeshPtr(q, &q->mesh); } else n.mesh = np;
    }
    if (n.cloud) { PointCloud q = *n.cloud; if (op == "color.adjust") adjustColors(q, c); else if (op == "color.clear") q.C.clear(); n.cloud = std::make_shared<const PointCloud>(std::move(q)); }
    n.name = op == "color.adjust" ? "Farbe anpassen" : op == "color.clear" ? "Farbe entfernen" : "Textur umwandeln";
    commit(n);
    return info();
  }
  const Mesh& M = needMesh();
  if (op == "mesh.holes") {
    auto h = findHoles(M);
    Json r = Json::array(), j = Json::object();
    for (size_t i = 0; i < h.size() && i < 500; i++) { Json q = Json::object(); q["index"] = i; q["perimeter"] = h[i].perimeter; q["diameter"] = h[i].diameter; q["center"] = Json::vec(h[i].center, 3); q["normal"] = Json::vec(h[i].normal, 3); r.push(q); }
    j["holes"] = r;
    return j;
  }
  Mesh m = M;
  m.tag.clear();
  if (op == "mesh.repair") { repairMesh(m, p); return done(std::move(m), "Netz reparieren"); }
  if (op == "mesh.islands") { int k = removeSmallComponents(m, a["minFraction"].f(0.02f), a["largestOnly"].b()); Json j = done(std::move(m), "Inseln entfernen"); j["removed"] = k; return j; }
  if (op == "mesh.smooth") {
    const std::vector<uint8_t>* mask = nullptr;
    if (a["selection"].b()) { if (!n.sel || n.sel->size() != m.F.size()) throw Error("Keine Fläche ausgewählt"); }
    std::vector<uint8_t> vm;
    if (a["selection"].b()) { vm.assign(m.V.size(), 0); for (size_t f = 0; f < m.F.size(); f++) if ((*n.sel)[f]) for (int k = 0; k < 3; k++) vm[m.F[f][k]] = 1; mask = &vm; }
    int it = std::clamp(a["iterations"].i(5), 1, 100); float s = std::clamp(a["strength"].f(0.5f), 0.f, 1.f);
    if (a["type"].s("feature") == "taubin") smoothTaubin(m, it, 0.2f + 0.45f * s, -(0.2f + 0.45f * s) * 1.06f, mask, p); else smoothBilateral(m, it, s, mask, p);
    return done(std::move(m), "Glätten", true);
  }
  if (op == "mesh.sharpen") { sharpenMesh(m, std::clamp(a["amount"].f(0.3f), 0.f, 1.f)); return done(std::move(m), "Schärfen", true); }
  if (op == "mesh.spikes") { int k = removeSpikes(m, std::clamp(a["sensitivity"].f(0.5f), 0.f, 1.f)); Json j = done(std::move(m), "Stacheln entfernen", true); j["changed"] = k; return j; }
  if (op == "mesh.simplify") {
    size_t t = a["faces"].l(0) > 0 ? (size_t)a["faces"].l() : a["percent"].d(0) > 0 ? (size_t)(m.F.size() * std::clamp(a["percent"].d(), 0.5, 100.) / 100) : 4;
    float e = a["maxError"].f(0);
    decimate(m, std::max<size_t>(4, t), e, p);
    return done(std::move(m), "Vereinfachen");
  }
  if (op == "mesh.subdivide") { if (m.F.size() > 3000000) throw Error("Das Netz ist schon sehr fein"); subdivide(m); return done(std::move(m), "Unterteilen"); }
  if (op == "mesh.remesh") {
    float e = a["edge"].f(1);
    if (e <= 0) throw Error("Kantenlänge muss grösser als 0 sein");
    if (meshArea(m) / (0.433 * e * e) > 6e6) throw Error("Diese Kantenlänge ergäbe über 6 Mio. Dreiecke – bitte grösser wählen");
    remeshIsotropic(m, e, 5, p);
    return done(std::move(m), "Neu vernetzen");
  }
  if (op == "mesh.fillHoles") { int k = fillHoles(m, a["maxPerimeter"].f(0), a["mode"].s("smooth") == "flat" ? HoleFill::Flat : HoleFill::Smooth, p); Json j = done(std::move(m), "Löcher schliessen"); j["filled"] = k; return j; }
  if (op == "mesh.fillHole") {
    auto h = findHoles(m); int i = a["index"].i(-1);
    if (i < 0 || i >= (int)h.size()) throw Error("Dieses Loch gibt es nicht mehr");
    fillHole(m, h[i], a["mode"].s("smooth") == "flat" ? HoleFill::Flat : HoleFill::Smooth);
    return done(std::move(m), "Loch schliessen");
  }
  if (op == "mesh.cut") {
    Vec3f v = v3(a["n"]); float l = v.norm(); if (l < 1e-6f) throw Error("Ungültige Schnittebene");
    cutPlane(m, v / l, a["d"].f() / l, a["cap"].b(true));
    return done(std::move(m), "Schneiden");
  }
  if (op == "texture.build") { textureFromScan(m, n.fromScan, a["dir"].s(), a["size"].i(4096), a["correction"].b(true), p); return done(std::move(m), "Textur erzeugen"); }
  throw Error("Unbekannte Operation: " + op);
}

Json Document::doSelect(const std::string& op) {
  DocState n = state();
  const bool onMesh = n.mesh && !n.mesh->empty();
  const size_t cnt = onMesh ? n.mesh->F.size() : n.cloud ? n.cloud->size() : 0;
  if (!cnt) throw Error("Nichts geladen");
  std::vector<uint8_t> s(cnt, 0);
  if (n.sel && n.sel->size() == cnt) s = *n.sel;
  if (op == "select.delete" || op == "select.keep") {
    if (op == "select.keep") for (auto& v : s) v = !v;
    size_t k = 0; for (auto v : s) k += v != 0;
    if (!k) throw Error(op == "select.keep" ? "Alles ist ausgewählt" : "Nichts ausgewählt");
    if (k == cnt) throw Error("Es bliebe nichts übrig");
    n.sel.reset(); n.dev.reset(); n.name = op == "select.keep" ? "Auswahl behalten" : "Auswahl löschen";
    if (onMesh) { Mesh m = *n.mesh; m.tag.clear(); removeFaces(m, s); m.N.clear(); n.part.reset(); n.mesh = meshPtr(std::move(m)); }
    else {
      const PointCloud& c = *n.cloud; PointCloud q;
      for (size_t i = 0; i < cnt; i++) if (!s[i]) { q.P.push_back(c.P[i]); if (!c.N.empty()) q.N.push_back(c.N[i]); if (!c.C.empty()) q.C.push_back(c.C[i]); if (!c.conf.empty()) q.conf.push_back(c.conf[i]); }
      n.cloud = std::make_shared<const PointCloud>(std::move(q));
    }
    commit(n);
    return info();
  }
  if (op == "select.clear") std::fill(s.begin(), s.end(), 0);
  else if (op == "select.all") std::fill(s.begin(), s.end(), 1);
  else if (op == "select.invert") for (auto& v : s) v = !v;
  else if (onMesh) {
    const Mesh& m = *n.mesh;
    if (op == "select.grow" || op == "select.shrink") {
      bool grow = op == "select.grow";
      std::vector<uint8_t> vm(m.V.size(), 0);
      for (size_t f = 0; f < cnt; f++) if ((s[f] != 0) == grow) for (int k = 0; k < 3; k++) vm[m.F[f][k]] = 1;
      for (size_t f = 0; f < cnt; f++) if (vm[m.F[f][0]] || vm[m.F[f][1]] || vm[m.F[f][2]]) s[f] = grow;
    } else if (op == "select.connected") {
      int c = 0; auto comp = faceComponents(m, &c); std::vector<uint8_t> hit(c, 0);
      for (size_t f = 0; f < cnt; f++) if (s[f]) hit[comp[f]] = 1;
      for (size_t f = 0; f < cnt; f++) s[f] = hit[comp[f]];
    } else throw Error("Unbekannte Operation: " + op);
  } else {
    // Punktwolke: Nachbarschaft über den Punktabstand
    const PointCloud& c = *n.cloud; float r = spacingOf(c) * 2.5f; PointIndex idx(c.P);
    auto step = [&](bool val) { std::vector<uint8_t> o = s; std::atomic<size_t> ch{0}; parallelFor(cnt, 1024, [&](size_t i) { if ((s[i] != 0) == val) return; std::vector<int> nb; idx.radius(c.P[i], r, nb); for (int k : nb) if ((s[k] != 0) == val) { o[i] = val; ch++; break; } }); s.swap(o); return ch.load(); };
    if (op == "select.grow") step(true); else if (op == "select.shrink") step(false);
    else if (op == "select.connected") { std::vector<int> st, nb; for (size_t i = 0; i < cnt; i++) if (s[i]) st.push_back((int)i); while (!st.empty()) { int i = st.back(); st.pop_back(); idx.radius(c.P[i], r, nb); for (int k : nb) if (!s[k]) { s[k] = 1; st.push_back(k); } } }
    else throw Error("Unbekannte Operation: " + op);
  }
  setSelection(std::move(s));
  return info();
}

Json Document::cadJson(const DocState& s) const {
  Json j = Json::object(), fs = Json::array();
  j["noise"] = s.part ? fin(s.part->noise) : Json(0.0); j["tolerance"] = s.part ? fin(s.part->tolerance) : Json(0.0);
  if (s.part) for (auto& f : s.part->features) {
    Json q = Json::object();
    q["id"] = f.id; q["type"] = typeName(f.type); q["p"] = Json::vec(f.p, 3); q["axis"] = Json::vec(f.axis, 3); q["u"] = Json::vec(f.u, 3);
    q["radius"] = fin(f.radius); q["diameter"] = fin(2 * f.radius); q["length"] = fin(f.length); q["width"] = fin(f.width); q["angle"] = fin(f.angle);
    q["concave"] = f.concave; q["through"] = f.through; q["a"] = f.a; q["b"] = f.b; q["rms"] = fin(f.rms); q["maxDev"] = fin(f.maxDev); q["coverage"] = fin(f.coverage);
    q["area"] = fin(f.area); q["confidence"] = fin(f.confidence); q["exact"] = f.exact;
    Json nb = Json::array(); for (int k : f.neighbors) nb.push(k); q["neighbors"] = nb;
    q["suggested"] = f.radius > 0 ? fin(cad::suggestDimension(2 * f.radius, std::max(0.02, std::max(s.part->noise, f.rms)))) : Json(0.0);
    fs.push(q);
  }
  j["features"] = fs;
  return j;
}
Json Document::doCad(const std::string& op, const Json& a, const Progress& p) {
  DocState n = state();
  if (op == "cad.features") return cadJson(n);
  needMesh();
  auto put = [&](std::shared_ptr<cad::Part> q, const char* name, bool undoable) {
    if (q->mesh.N.size() != q->mesh.V.size()) computeNormals(q->mesh);
    n.mesh = MeshPtr(q, &q->mesh); n.part = q; n.sel.reset(); n.dev.reset(); n.name = name;
    commit(n, undoable);
    Json j = cadJson(n); j["info"] = info();
    return j;
  };
  if (op == "cad.analyze") {
    cad::AnalyzeOptions o; o.tolerance = a["tolerance"].d(0); o.sensitivity = std::clamp(a["sensitivity"].d(0.5), 0., 1.); o.minArea = a["minArea"].d(0);
    if (!n.original) n.original = n.mesh;
    auto q = std::make_shared<cad::Part>(cad::analyze(*n.mesh, o, p));
    return put(q, "Formen erkennen", true);
  }
  if (op == "cad.relations") {
    Json r = Json::array(), j = Json::object();
    if (n.part) for (auto& e : cad::findRelations(*n.part, a["angleTol"].d(1.5), a["distTol"].d(0.2))) {
      static const char* t[] = {"parallel", "perpendicular", "coaxial", "equalRadius", "coplanar", "angle"};
      Json q = Json::object(); q["type"] = t[std::clamp((int)e.type, 0, 5)]; q["a"] = e.a; q["b"] = e.b; q["value"] = fin(e.value); q["target"] = fin(e.target); r.push(q);
    }
    j["relations"] = r;
    return j;
  }
  // Ab hier wird geändert; ohne Analyse (z. B. Bohrung in unbearbeitetes Netz setzen) wird sie zuerst ausgeführt
  if (!n.original) n.original = n.mesh;
  std::shared_ptr<cad::Part> q;
  if (n.part) q = std::make_shared<cad::Part>(*n.part);
  else q = std::make_shared<cad::Part>(cad::analyze(*n.mesh, {}, sub(p, 0, 0.5f)));
  Progress sp = n.part ? p : sub(p, 0.5f, 1);
  if (op == "cad.correct") {
    cad::CorrectOptions o; o.parallelPerpendicular = a["parallelPerpendicular"].b(true); o.coaxial = a["coaxial"].b(true); o.roundDimensions = a["roundDimensions"].b(false); o.angleTol = a["angleTol"].d(1.5);
    for (auto& i : a["only"].items()) o.only.push_back(i.i());
    cad::correct(*q, o, sp);
    return put(q, "Geometrie korrigieren", true);
  }
  if (op == "cad.edit") {
    cad::Edit e;
    auto num = [&](const char* k, double& v) { if (a.has(k)) v = a[k].d(NAN); };
    num("diameter", e.diameter); num("radius", e.radius); num("length", e.length); num("width", e.width); num("angle", e.angle); num("offset", e.offset);
    if (a["move"].size() == 3) e.move = v3d(a["move"]);
    e.alignTo = a["alignTo"].i(-1); e.alignMode = a["alignMode"].i(0);
    cad::edit(*q, a["id"].i(-1), e, sp);
    return put(q, "Mass ändern", true);
  }
  if (op == "cad.distance") { cad::setDistance(*q, a["a"].i(-1), a["b"].i(-1), a["distance"].d(), sp); return put(q, "Abstand setzen", true); }
  if (op == "cad.remove") { cad::removeFeature(*q, a["id"].i(-1), sp); return put(q, "Form entfernen", true); }
  if (op == "cad.addBore") { cad::addBore(*q, v3d(a["point"]), v3d(a["axis"]), a["diameter"].d(), a["depth"].d(0), sp); return put(q, "Bohrung hinzufügen", true); }
  if (op == "cad.addShaft") { cad::addShaft(*q, v3d(a["point"]), v3d(a["axis"]), a["diameter"].d(), a["height"].d(), sp); return put(q, "Zapfen hinzufügen", true); }
  if (op == "cad.addBox") { cad::addBox(*q, v3d(a["point"]), v3d(a["axis"]), a["u"].size() == 3 ? v3d(a["u"]) : Vec3d(1, 0, 0), a["length"].d(), a["width"].d(), a["height"].d(), sp); return put(q, "Quader hinzufügen", true); }
  if (op == "cad.fitSelection") {
    if (!n.part) throw Error("Zuerst „Formen erkennen“ ausführen");
    std::vector<int> f;
    if (n.sel && n.sel->size() == n.mesh->F.size()) for (size_t i = 0; i < n.sel->size(); i++) if ((*n.sel)[i]) f.push_back((int)i);
    if (f.size() < 4) throw Error("Zuerst die Fläche auswählen");
    int id = cad::fitSelection(*q, f, typeOf(a["type"].s("auto")));
    Json j = put(q, "Form einpassen", true); j["id"] = id;
    return j;
  }
  throw Error("Unbekannte Operation: " + op);
}

Json Document::doMeasure(const std::string& op, const Json& a, const Progress& p) {
  Json j = Json::object();
  if (op == "measure.circle") {
    std::vector<Vec3f> q; for (auto& e : a["points"].items()) q.push_back(v3(e));
    auto r = fitCircle3d(q);
    j["ok"] = r.ok; j["center"] = Json::vec(r.c, 3); j["normal"] = Json::vec(r.n, 3); j["diameter"] = fin(2 * r.r); j["rms"] = fin(r.rms);
    return j;
  }
  const Mesh& m = needMesh();
  auto face = [&](const char* k) { int f = a[k].i(-1); if (f < 0 || f >= (int)m.F.size()) throw Error("Bitte eine Stelle auf dem Netz antippen"); return f; };
  if (op == "measure.round") {
    auto r = measureRoundAt(m, face("face"), v3(a["p"]));
    j["kind"] = r.kind == 1 ? "cylinder" : r.kind == 2 ? "sphere" : "none"; j["center"] = Json::vec(r.c, 3); j["axis"] = Json::vec(r.axis, 3); j["diameter"] = fin(2 * r.radius); j["rms"] = fin(r.rms); j["concave"] = r.concave;
  } else if (op == "measure.thickness") j["thickness"] = fin(wallThicknessAt(m, face("face"), v3(a["p"])));
  else if (op == "measure.angle") j["angle"] = fin(angleBetweenFaces(m, face("f1"), face("f2")));
  else if (op == "measure.geodesic") {
    std::vector<Vec3f> path; float l = geodesicDistance(m, v3(a["a"]), face("fa"), v3(a["b"]), face("fb"), &path);
    if (!(l >= 0)) throw Error("Die Punkte liegen nicht auf derselben zusammenhängenden Fläche");
    j["length"] = fin(l); Json q = Json::array(); for (auto& v : path) q.push(Json::vec(v, 3)); j["path"] = q;
  } else if (op == "measure.section") {
    Vec3f n = v3(a["n"]); float l = n.norm(); if (l < 1e-6f) throw Error("Ungültige Schnittebene");
    n /= l;
    Json r = Json::array();
    Vec3f u = n.unitOrthogonal(); if (std::fabs(n.y()) < 0.9f) u = Vec3f(0, 1, 0).cross(n).normalized(); else u = Vec3f(1, 0, 0) - n * n.x(), u.normalize();
    Vec3f v = n.cross(u);
    for (auto& c : sectionContours(m, n, a["d"].f() / l)) {
      if (c.size() < 2) continue;
      float len = 0, u0 = 1e30f, u1 = -1e30f, v0 = 1e30f, v1 = -1e30f; Json pts = Json::array();
      for (size_t i = 0; i < c.size(); i++) { if (i) len += (c[i] - c[i - 1]).norm(); float x = c[i].dot(u), y = c[i].dot(v); u0 = std::min(u0, x); u1 = std::max(u1, x); v0 = std::min(v0, y); v1 = std::max(v1, y); pts.push(Json::vec(c[i], 3)); }
      Json q = Json::object(); q["length"] = len; q["width"] = u1 - u0; q["height"] = v1 - v0; q["points"] = pts; r.push(q);
    }
    j["loops"] = r;
  } else throw Error("Unbekannte Operation: " + op);
  return j;
}

Json Document::doPrint(const std::string& op, const Json& a, const Progress& p) {
  const Mesh& M = needMesh();
  DocState n = state();
  const Eigen::Affine3f toZ = n.up == 'z' ? Eigen::Affine3f::Identity() : Eigen::Affine3f(Eigen::AngleAxisf((float)M_PI / 2, Vec3f::UnitX()));   // y oben -> z oben
  auto done = [&](Mesh m, const Eigen::Affine3f* T, const char* name) {
    if (m.empty()) throw Error("Es bliebe nichts übrig");
    m.tag.clear(); computeNormals(m);
    if (T) moveRest(n, *T);
    n.mesh = meshPtr(std::move(m)); n.part.reset(); n.sel.reset(); n.dev.reset(); n.name = name;
    commit(n);
    return info();
  };
  auto drop = [](const Mesh& m) { BBox b = bboxOf(m.V); return Eigen::Affine3f(Eigen::Translation3f(-b.center().x(), -b.center().y(), -b.lo.z())); };
  if (op == "print.check") {
    Mesh m = M; if (n.up != 'z') transform(m, toZ);
    auto r = checkPrint(m, a["overhang"].f(45), a["minWall"].f(0.8f), a["density"].f(1.24f), p);
    Json j = Json::object();
    j["closed"] = r.closed; j["holes"] = r.holes; j["nonManifold"] = r.nonManifold; j["components"] = r.components; j["volume"] = fin(r.volume); j["area"] = fin(r.area); j["size"] = Json::vec(r.size, 3);
    j["overhangArea"] = fin(r.overhangArea); j["contactArea"] = fin(r.contactArea); j["minThickness"] = fin(r.minThickness); j["thinFraction"] = fin(r.thinFraction); j["weightGrams"] = fin(r.weightGrams);
    Json h = Json::array(); for (auto& s : r.hints) h.push(s); j["hints"] = h;
    return j;
  }
  if (op == "print.prepare") {
    PrintPrepOptions o; o.repair = a["repair"].b(true); o.closeHoles = a["closeHoles"].b(true); o.autoOrient = a["autoOrient"].b(true); o.flatBase = a["flatBase"].b(true); o.flatBaseCut = a["flatBaseCut"].f(0.2f);
    o.overhangDeg = a["overhang"].f(45); o.dropToBed = a["dropToBed"].b(true);
    Mesh m = M; m.tag.clear(); if (n.up != 'z') transform(m, toZ);
    Eigen::Affine3f T = preparePrint(m, o, p) * toZ;
    n.up = 'z';
    return done(std::move(m), &T, "Druckvorbereitung");
  }
  if (op == "print.orientations") {
    Mesh m = M; if (n.up != 'z') transform(m, toZ);
    auto r = suggestOrientations(m, a["overhang"].f(45), 6);
    orient_.clear();
    Json q = Json::array(), j = Json::object();
    for (size_t i = 0; i < r.size(); i++) { orient_.push_back(r[i].R); Json e = Json::object(); e["index"] = i; e["overhangArea"] = fin(r[i].overhangArea); e["contactArea"] = fin(r[i].contactArea); e["height"] = fin(r[i].height); e["score"] = fin(r[i].score); q.push(e); }
    j["orientations"] = q;
    return j;
  }
  if (op == "print.orient" || op == "print.placeOnFace") {
    Eigen::Matrix3f R;
    if (op == "print.orient") { int i = a["index"].i(-1); if (i < 0 || i >= (int)orient_.size()) throw Error("Zuerst Aufstellungen berechnen"); R = orient_[i]; }
    else { int f = a["face"].i(-1); if (f < 0 || f >= (int)M.F.size()) throw Error("Bitte eine Fläche antippen"); R = Eigen::Quaternionf::FromTwoVectors(toZ.linear() * faceNormal(M, f), Vec3f(0, 0, -1)).toRotationMatrix(); }
    Eigen::Affine3f T = Eigen::Affine3f(R) * toZ;
    Mesh m = M; transform(m, T);
    auto D = drop(m); transform(m, D); T = D * T;
    n.up = 'z';
    return done(std::move(m), &T, "Aufstellen");
  }
  if (op == "print.hollow") { Mesh m = M; m.tag.clear(); hollow(m, a["wall"].f(2), a["drain"].f(0), p); return done(std::move(m), nullptr, "Aushöhlen"); }
  if (op == "print.scale") {
    float f = a["factor"].f(1); Vec3f s(a["x"].f(f), a["y"].f(f), a["z"].f(f));
    if (!(s.minCoeff() > 1e-4f && s.maxCoeff() < 1e4f)) throw Error("Ungültiger Massstab");
    Eigen::Affine3f T(Eigen::Scaling(s)); Mesh m = M; transform(m, T);
    return done(std::move(m), &T, "Skalieren");
  }
  throw Error("Unbekannte Operation: " + op);
}

Json Document::doExport(const Json& a, const Progress& p) {
  DocState n = state();
  std::string path = a["path"].s(), e = path.substr(path.find_last_of('.') + 1);
  for (auto& c : e) c = (char)tolower(c);
  ExportOptions o;
  o.scale = a["scale"].f(1); if (!(o.scale > 0)) o.scale = 1;
  o.zUp = a["zUp"].b() && n.up != 'z'; o.ascii = a["ascii"].b(); o.colors = a["colors"].b(true); o.name = a["name"].s("Scany");
  Json j = Json::object(), files = Json::array();
  if (a["what"].s("mesh") == "cloud") {
    if (n.cloud && !n.cloud->empty()) savePointCloud(path, *n.cloud, o);
    else {   // ohne Punktwolke: Eckpunkte des Netzes
      Mesh M = needMesh(); if (M.N.size() != M.V.size()) computeNormals(M);
      PointCloud c; c.P = M.V; c.N = M.N; if (M.C.size() == M.V.size()) c.C = M.C;
      savePointCloud(path, c, o);
    }
  } else if (e == "step" || e == "stp") {
    const Mesh& M = needMesh();
    cad::Part q; if (n.part) q = *n.part; else q.mesh = M;
    if (o.zUp || o.scale != 1) {
      Eigen::Affine3f T = Eigen::Affine3f(Eigen::Scaling(o.scale)) * (o.zUp ? Eigen::Affine3f(Eigen::AngleAxisf((float)M_PI / 2, Vec3f::UnitX())) : Eigen::Affine3f::Identity());
      transform(q.mesh, T); Mat3d R = (T.linear() / o.scale).cast<double>();
      for (auto& f : q.features) { f.p = R * f.p * o.scale; f.axis = R * f.axis; f.u = R * f.u; f.radius *= o.scale; f.length *= o.scale; f.width *= o.scale; }
    }
    auto r = cad::exportStep(path, q, o.name, a["maxFacets"].i(20000), p);
    j["planes"] = r.planes; j["cylinders"] = r.cylinders; j["cones"] = r.cones; j["spheres"] = r.spheres; j["facets"] = r.facets; j["solid"] = r.solid; if (!r.note.empty()) j["note"] = r.note;
  } else saveMesh(path, needMesh(), o, p);
  int64_t bytes = 0;
  std::string stem = path.substr(0, path.find_last_of('.'));
  for (const std::string& f : {path, e == "obj" ? stem + ".mtl" : std::string(), e == "obj" ? stem + ".jpg" : std::string(), e == "obj" ? stem + ".png" : std::string()}) { struct stat st{}; if (!f.empty() && stat(f.c_str(), &st) == 0 && st.st_size > 0) { bytes += st.st_size; files.push(f); } }
  j["bytes"] = bytes; j["files"] = files;
  return j;
}

// ---- Eigenes Format: gzip-Strom aus benannten Blöcken ---------------------------------------------
namespace {
struct Out {
  gzFile f; bool ok = true;
  void raw(const void* d, size_t n) { const char* p = (const char*)d; while (n && ok) { unsigned k = (unsigned)std::min<size_t>(n, 1u << 28); ok = gzwrite(f, p, k) == (int)k; p += k; n -= k; } }
  void head(const char* tag, uint64_t n) { raw(tag, 4); raw(&n, 8); }
  template <class T> void vec(const char* tag, const std::vector<T>& v) { if (v.empty()) return; head(tag, v.size() * sizeof(T)); raw(v.data(), v.size() * sizeof(T)); }
  void str(const char* tag, const std::string& s) { head(tag, s.size()); raw(s.data(), s.size()); }
};
void putMesh(Out& o, const Mesh& m) {
  o.str("MSH{", ""); o.vec("V   ", m.V); o.vec("F   ", m.F); o.vec("N   ", m.N); o.vec("C   ", m.C); o.vec("UV  ", m.UV); o.vec("TAG ", m.tag);
  if (m.texture && !m.texture->empty()) o.vec("TEX ", jpegEncode(*m.texture, 95));
  o.str("}   ", "");
}
template <class T> void take(std::vector<T>& v, const std::string& b) { v.resize(b.size() / sizeof(T)); memcpy((void*)v.data(), b.data(), v.size() * sizeof(T)); }
}  // namespace

void Document::save(const std::string& path, const Progress& p) const {
  DocState n = state();
  report(p, 0.05f, "Speichern");
  std::string tmp = path + ".part";
  Out o{gzopen(tmp.c_str(), "wb1")};
  if (!o.f) throw Error("Datei kann nicht geschrieben werden");
  gzbuffer(o.f, 1 << 18);
  o.raw("SCANY1\n", 7);
  Json h = Json::object(); h["up"] = std::string(1, n.up); h["name"] = n.name; h["fromScan"] = mat(n.fromScan.matrix());
  if (n.part) { h["cad"] = cadJson(n); }
  o.str("HEAD", h.dump());
  if (n.markers) o.vec("MRK ", *n.markers);
  if (n.cloud) { o.str("CLD{", ""); o.vec("P   ", n.cloud->P); o.vec("N   ", n.cloud->N); o.vec("C   ", n.cloud->C); o.vec("CONF", n.cloud->conf); o.str("}   ", ""); }
  report(p, 0.3f, "Speichern");
  if (n.mesh) { o.str("CUR ", ""); putMesh(o, *n.mesh); }
  if (n.original) { if (n.original == n.mesh) o.str("ORG=", ""); else { o.str("ORG ", ""); putMesh(o, *n.original); } }
  report(p, 0.6f, "Speichern");
  if (n.raw) { o.str("RAW ", ""); putMesh(o, *n.raw); }
  o.str("END ", "");
  bool ok = o.ok;
  ok = gzclose(o.f) == Z_OK && ok;
  if (!ok || rename(tmp.c_str(), path.c_str()) != 0) { bool full = errno == ENOSPC; unlink(tmp.c_str()); throw Error(full ? "Der Speicher des Handys ist voll" : "Speichern fehlgeschlagen"); }
  report(p, 1, "Gespeichert");
}
DocState Document::load(const std::string& path, const Progress& p) const {
  gzFile f = gzopen(path.c_str(), "rb");
  if (!f) throw Error("Projektdatei fehlt");
  struct G { gzFile f; ~G() { gzclose(f); } } g{f};
  gzbuffer(f, 1 << 18);
  auto rd = [&](void* d, size_t n) { char* q = (char*)d; while (n) { unsigned k = (unsigned)std::min<size_t>(n, 1u << 28); if (gzread(f, q, k) != (int)k) throw Error("Projektdatei ist beschädigt"); q += k; n -= k; } };
  char mg[7]; rd(mg, 7);
  if (memcmp(mg, "SCANY1\n", 7)) throw Error("Unbekanntes Dateiformat");
  DocState n; Json cadj; std::string target = "CUR ";
  PointCloud pc; Mesh m; bool inCloud = false, inMesh = false, orgSame = false;
  report(p, 0.1f, "Projekt laden");
  struct stat st{}; stat(path.c_str(), &st);
  for (int guard = 0; guard < 1000; guard++) {
    char t[5] = {}; uint64_t len; rd(t, 4); rd(&len, 8);
    if (len > (uint64_t)std::max<int64_t>(1 << 20, st.st_size) * 1100) throw Error("Projektdatei ist beschädigt");
    std::string b(len, 0); if (len) rd(b.data(), len);
    std::string tag(t);
    if (tag == "END ") break;
    if (tag == "HEAD") { Json h = Json::parse(b); n.up = h["up"].s("y") == "z" ? 'z' : 'y'; n.name = h["name"].s(); cadj = h["cad"]; if (h["fromScan"].size() == 16) n.fromScan = affine(h["fromScan"]); }
    else if (tag == "MRK ") { std::vector<Vec3f> k; take(k, b); n.markers = std::make_shared<const std::vector<Vec3f>>(std::move(k)); }
    else if (tag == "CLD{") { inCloud = true; pc = {}; }
    else if (tag == "MSH{") { inMesh = true; m = {}; }
    else if (tag == "CUR " || tag == "ORG " || tag == "RAW ") target = tag;
    else if (tag == "ORG=") orgSame = true;
    else if (tag == "}   ") {
      if (inCloud) { for (auto* q : {&pc.N}) if (!q->empty() && q->size() != pc.P.size()) q->clear(); n.cloud = std::make_shared<const PointCloud>(std::move(pc)); inCloud = false; }
      else if (inMesh) {
        for (auto& q : m.F) for (int k = 0; k < 3; k++) if (q[k] < 0 || q[k] >= (int)m.V.size()) throw Error("Projektdatei ist beschädigt");
        if (m.UV.size() != m.F.size() * 3) { m.UV.clear(); m.texture.reset(); }
        if (m.tag.size() != m.F.size()) m.tag.clear();
        if (m.C.size() != m.V.size()) m.C.clear();
        auto q = meshPtr(std::move(m)); m = {}; inMesh = false;
        (target == "CUR " ? n.mesh : target == "ORG " ? n.original : n.raw) = q;
      }
    } else if (inCloud) { if (tag == "P   ") take(pc.P, b); else if (tag == "N   ") take(pc.N, b); else if (tag == "C   ") take(pc.C, b); else if (tag == "CONF") take(pc.conf, b); }
    else if (inMesh) {
      if (tag == "V   ") take(m.V, b); else if (tag == "F   ") take(m.F, b); else if (tag == "N   ") take(m.N, b); else if (tag == "C   ") take(m.C, b); else if (tag == "UV  ") take(m.UV, b); else if (tag == "TAG ") take(m.tag, b);
      else if (tag == "TEX ") { auto im = jpegDecode((const uint8_t*)b.data(), b.size(), 3); if (!im.empty()) m.texture = std::make_shared<ImageU8>(std::move(im)); }
    }
  }
  if (orgSame) n.original = n.mesh;
  if (n.mesh && cadj["features"].size() && !n.mesh->tag.empty()) {
    auto q = std::make_shared<cad::Part>();
    q->mesh = *n.mesh; q->noise = cadj["noise"].d(); q->tolerance = cadj["tolerance"].d();
    for (auto& e : cadj["features"].items()) {
      cad::Feature x; x.id = e["id"].i(); x.type = typeOf(e["type"].s()); x.p = v3d(e["p"]); x.axis = v3d(e["axis"]); x.u = v3d(e["u"]); x.radius = e["radius"].d(); x.length = e["length"].d(); x.width = e["width"].d(); x.angle = e["angle"].d();
      x.concave = e["concave"].b(); x.through = e["through"].b(); x.a = e["a"].i(-1); x.b = e["b"].i(-1); x.rms = e["rms"].d(); x.maxDev = e["maxDev"].d(); x.coverage = e["coverage"].d(); x.area = e["area"].d(); x.confidence = e["confidence"].f(); x.exact = e["exact"].b();
      for (auto& k : e["neighbors"].items()) x.neighbors.push_back(k.i());
      q->features.push_back(x);
    }
    bool same = n.original == n.mesh;
    n.part = q; n.mesh = MeshPtr(q, &q->mesh); if (same) n.original = n.mesh;
  }
  report(p, 1, "Geladen");
  return n;
}

// ---- Mehrere Dokumente ------------------------------------------------------------------------------
static PointCloud cloudOf(const DocState& s, size_t target) {
  if (s.mesh && !s.mesh->empty()) return samplePoints(*s.mesh, target);
  if (!s.cloud || s.cloud->empty()) throw Error("Ein Scan ist noch nicht verarbeitet");
  PointCloud c = *s.cloud;
  if (c.N.size() != c.P.size()) estimateNormals(c, 16);
  if (c.size() > target) voxelDownsample(c, spacingOf(c) * std::sqrt((float)c.size() / target));
  return c;
}
Json docAlign(Document& A, Document& B, const Json& a, const Progress& p) {
  std::string mode = a["mode"].s("auto");
  RegResult r;
  Json j = Json::object();
  std::vector<Vec3f> s, d;
  if (mode == "points") {
    for (auto& e : a["src"].items()) s.push_back(v3(e));
    for (auto& e : a["dst"].items()) d.push_back(v3(e));
    if (s.size() < 3 || s.size() != d.size()) throw Error("Es braucht mindestens drei Punktpaare");
  }
  Pose fromMarkers = Pose::Identity();
  if (mode == "markers") {
    auto ma = A.state().markers, mb = B.state().markers;
    if (!ma || !mb || ma->size() < 3 || mb->size() < 3) throw Error("Auf mindestens einem Scan wurden weniger als drei Klebemarker erkannt. Bitte „Auto“ oder „Punkte“ verwenden.");
    auto q = registerMarkers(*ma, *mb, 1.2f);
    if (!q.ok) throw Error("Die Marker lassen sich nicht eindeutig zuordnen (zu wenige gemeinsame oder zu regelmässig geklebt). Bitte „Auto“ oder „Punkte“ verwenden.");
    fromMarkers = q.T; r = q;
  }
  report(p, 0.02f, "Oberflächen vorbereiten");
  PointCloud src = cloudOf(A.state(), 120000), dst = cloudOf(B.state(), 250000);
  float maxDist = a["maxDist"].f(0);
  if (maxDist <= 0) maxDist = std::max(2.f, bboxOf(dst.P).diag() * 0.02f);
  IcpOptions o; o.maxDist = maxDist;
  if (mode == "points") {
    r = registerPoints(s, d);
    if (!r.ok) throw Error("Die Punktpaare passen nicht zusammen (liegen sie auf einer Linie?)");
    RegResult f = icp(src, dst, r.T, o, sub(p, 0.1f, 1));
    if (f.ok) r = f; else { r.fitness = f.fitness; r.rmse = f.rmse; }
  } else if (mode == "markers") {
    o.maxDist = std::max(1.f, spacingOf(dst) * 5);
    RegResult f = icp(src, dst, fromMarkers, o, sub(p, 0.1f, 1));
    // Feinausrichtung nur übernehmen, wenn sie bei den Markern bleibt
    if (f.ok && (f.T.translation() - fromMarkers.translation()).norm() < 3 && Eigen::AngleAxisf(f.T.linear().transpose() * fromMarkers.linear()).angle() < 0.05f) r.T = f.T;
  } else if (mode == "icp") {
    Pose init = Pose::Identity(); if (a["init"].size() == 16) init = poseFromJson(a["init"]);
    r = icp(src, dst, init, o, sub(p, 0.1f, 1));
  } else {
    r = registerGlobal(src, dst, sub(p, 0.05f, 0.85f));
    if (r.ok) { o.maxDist = std::max(1.f, spacingOf(dst) * 6); RegResult f = icp(src, dst, r.T, o, sub(p, 0.85f, 1)); if (f.ok && f.fitness > 0.5f * r.fitness) r = f; }
  }
  j["ok"] = r.ok; j["matrix"] = mat(r.T.matrix()); j["fitness"] = fin(r.fitness); j["rmse"] = fin(r.rmse);
  return j;
}
std::unique_ptr<Document> docMerge(const std::vector<Document*>& docs, const Json& a, const Progress& p) {
  if (docs.empty()) throw Error("Nichts zum Zusammenführen");
  const Json& ps = a["poses"];
  std::vector<DocState> st; std::vector<Pose> poses;
  for (size_t i = 0; i < docs.size(); i++) {
    st.push_back(docs[i]->state());
    Pose T = Pose::Identity();
    if (ps.size() >= 16 * (i + 1)) { Json q = Json::array(); for (int k = 0; k < 16; k++) q.push(ps[(int)(i * 16 + k)].f()); T = poseFromJson(q); }
    poses.push_back(T);
  }
  auto out = std::make_unique<Document>();
  DocState n;
  n.name = "Zusammenführen"; n.up = st[0].up;
  if (docs.size() == 1) {      // Kopie
    n = st[0];
    out->set(n);
    if (!poses[0].isApprox(Pose::Identity())) { Json t = Json::object(); t["matrix"] = mat(poses[0].matrix()); out->run("transform", t); out->set(out->state()); }
    return out;
  }
  std::vector<PointCloud> own(docs.size());
  std::vector<const PointCloud*> cl;
  bool allCloud = true;
  for (auto& s : st) allCloud &= s.cloud && !s.cloud->empty();
  for (size_t i = 0; i < st.size(); i++) {
    if (allCloud) cl.push_back(st[i].cloud.get());
    else {   // Netze: Eckpunkte in Netzdichte abtasten
      if (st[i].mesh) own[i] = samplePoints(*st[i].mesh, std::clamp<size_t>(st[i].mesh->V.size(), 50000, 1500000)); else if (st[i].cloud) own[i] = *st[i].cloud; else throw Error("Ein Scan ist noch nicht verarbeitet");
      cl.push_back(&own[i]);
    }
  }
  float voxel = a["voxel"].f(0);
  if (voxel <= 0) { voxel = 0; for (auto* c : cl) voxel = std::max(voxel, spacingOf(*c)); }
  report(p, 0.05f, "Lagen gemeinsam verfeinern");
  try {
    std::vector<Pose> fine = poses;
    auto r = refineMulti(cl, fine, std::max(1.5f, voxel * 5), sub(p, 0.05f, 0.4f));
    bool ok = true; for (size_t i = 1; i < r.size(); i++) ok &= r[i].ok || r[i].fitness == 0;
    if (ok) for (size_t i = 0; i < r.size(); i++) if (r[i].ok) poses[i] = fine[i];
  } catch (const Error& e) { LOGW("doc", "Feinausrichtung: %s", e.what()); }
  PointCloud c = mergeClouds(cl, poses, voxel, sub(p, 0.4f, 0.65f));
  if (a["mesh"].b(true)) {
    PoissonOptions o;
    float ext = bboxOf(c.P).size().maxCoeff();
    o.depth = std::clamp((int)std::ceil(std::log2(ext * 1.1f / std::max(voxel, 1e-3f))), 8, 10); o.trim = 6.5f; o.color = !c.C.empty();
    if (c.N.size() != c.P.size()) estimateNormals(c, 16);
    Mesh m = poissonMesh(c, o, stage(p, 0.65f, 0.93f, "Gemeinsames Netz berechnen"));
    repairMesh(m, stage(p, 0.93f, 0.98f, "Netz reparieren"));
    removeSmallComponents(m, 0.01f);
    if (m.empty()) throw Error("Aus den Scans liess sich kein gemeinsames Netz erzeugen");
    computeNormals(m);
    n.mesh = meshPtr(std::move(m)); n.original = n.mesh;
  }
  n.cloud = std::make_shared<const PointCloud>(std::move(c));
  out->set(std::move(n));
  report(p, 1, "Fertig");
  return out;
}
}  // namespace scany

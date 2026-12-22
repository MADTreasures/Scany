// Wavefront OBJ mit Eckpunktfarben, MTL und JPEG-Textur.
#include <algorithm>
#include "geom/mesh_ops.h"
#include "geom/topology.h"
#include "io/textio.h"

namespace scany::io {

void saveObj(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p) {
  Placement q{o.scale, o.zUp};
  size_t nV = m.V.size(), nF = m.F.size();
  bool N = m.N.size() == nV, tex = o.colors && m.UV.size() == 3 * nF && m.texture && !m.texture->empty();
  bool C = o.colors && !tex && m.C.size() == nV;
  std::string base = stem(path), dir = directory(path), name;
  for (char c : o.name) name += (unsigned char)c < 33 ? '_' : c;
  Out f(path);
  f.s("# Scany – Einheit mm\n");
  if (tex) {
    auto jpg = jpegEncode(*m.texture, 92);
    if (jpg.empty()) throw Error("Die Textur konnte nicht gespeichert werden.");
    Out j(dir + base + ".jpg");
    j.raw(jpg.data(), jpg.size());
    j.close();
    Out t(dir + base + ".mtl");
    t.s("# Scany\nnewmtl scan\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nillum 1\nmap_Kd ").s(base).s(".jpg\n");
    t.close();
    f.s("mtllib ").s(base).s(".mtl\n");
  }
  f.s("o ").s(name.empty() ? "Scany" : name).c('\n');
  for (size_t v = 0; v < nV; v++) {
    if (v % 200000 == 0) report(p, 0.4f * v / nV, "Datei wird geschrieben");
    Vec3f x = q.pos(m.V[v]);
    f.s("v ").f(x.x()).c(' ').f(x.y()).c(' ').f(x.z());
    if (C) for (size_t k = 0; k < 3; k++) f.c(' ').f(std::round(m.C[v][k] / 255.f * 1e4f) / 1e4f);
    f.c('\n');
  }
  if (N) for (size_t v = 0; v < nV; v++) { Vec3f n = q.dir(m.N[v]); f.s("vn ").f(n.x()).c(' ').f(n.y()).c(' ').f(n.z()).c('\n'); }
  std::vector<int> uvId;
  if (tex) {  // gleiche UV an einem Eckpunkt nur einmal schreiben
    uvId.assign(3 * nF, -1);
    auto vc = topo::vertexCorners(m.F, nV);
    int n = 0;
    for (size_t v = 0; v < nV; v++)
      for (uint32_t a = vc.off[v]; a < vc.off[v + 1]; a++) {
        int c = vc.c[a];
        for (uint32_t b = vc.off[v]; b < a && uvId[(size_t)c] < 0; b++) if (m.UV[(size_t)vc.c[b]] == m.UV[(size_t)c]) uvId[(size_t)c] = uvId[(size_t)vc.c[b]];
        if (uvId[(size_t)c] < 0) { uvId[(size_t)c] = n++; f.s("vt ").f(m.UV[(size_t)c].x()).c(' ').f(m.UV[(size_t)c].y()).c('\n'); }
      }
    f.s("usemtl scan\n");
  }
  for (size_t i = 0; i < nF; i++) {
    if (i % 200000 == 0) report(p, 0.5f + 0.5f * i / nF, "Datei wird geschrieben");
    f.c('f');
    for (int k = 0; k < 3; k++) {
      long long v = m.F[i][k] + 1;
      f.c(' ').i(v);
      if (tex) f.c('/').i(uvId[3 * i + (size_t)k] + 1);
      if (N) f.s(tex ? "/" : "//").i(v);
    }
    f.c('\n');
  }
  f.close();
}

namespace {
struct Material { std::string name; Rgba kd{200, 200, 200, 255}; bool hasKd = false; int tex = -1; };

void loadMtl(const std::string& path, std::vector<Material>& mats, CornerMaterial& cm) {
  std::unique_ptr<MappedFile> f;
  try { f.reset(new MappedFile(path)); } catch (const Error&) { return; }  // fehlende MTL ist kein Fehler
  Material* cur = nullptr;
  for (Scan s{f->begin(), f->end()}; s.p < s.e; s.nextLine()) {
    auto w = s.word();
    if (w == "newmtl") { mats.push_back({}); cur = &mats.back(); cur->name = std::string(s.line()); }
    else if (cur && w == "Kd") {
      double c;
      cur->hasKd = true;
      for (size_t k = 0; k < 3 && s.num(c); k++) cur->kd[k] = (uint8_t)std::clamp(c * 255 + 0.5, 0.0, 255.0);
    } else if (cur && w == "map_Kd") {
      std::string file(s.line());
      while (!file.empty() && file[0] == '-') {  // Optionen wie "-s 1 1 1" überspringen
        Scan t{file.data(), file.data() + file.size()};
        t.word();
        double d;
        while (t.num(d)) {}
        t.skipBlank();
        file = std::string(t.p, t.e);
      }
      std::replace(file.begin(), file.end(), '\\', '/');
      auto img = loadTexture(directory(path) + file);
      if (!img && file.find('/') != std::string::npos) img = loadTexture(directory(path) + file.substr(file.find_last_of('/') + 1));
      if (img) { cur->tex = (int)cm.tex.size(); cm.tex.push_back(img); }
    }
  }
}
}  // namespace

Mesh loadObj(const std::string& path, const Progress& p, PointCloud* cloud) {
  MappedFile f(path);
  Mesh m;
  std::vector<Vec2f> vt;
  std::vector<Vec3f> vn;
  std::vector<int> cornerUv;
  std::vector<Material> mats;
  std::vector<int> faceMat;
  CornerMaterial cm;
  int mat = -1;
  bool anyUv = false, anyMat = false;
  size_t line = 0;
  std::vector<std::array<int, 2>> poly;
  for (Scan s{f.begin(), f.end()}; s.p < s.e; s.nextLine()) {
    if (++line % 500000 == 0) report(p, 0.8f * (float)(s.p - f.begin()) / f.size(), "Datei wird gelesen");
    auto w = s.word();
    if (w == "v") {
      double x[7];
      int n = 0;
      while (n < 7 && s.num(x[n])) n++;
      for (int k = n; k < 3; k++) x[k] = NAN;
      m.V.push_back(Vec3f((float)x[0], (float)x[1], (float)x[2]));
      if (n >= 6) {
        int o = n == 7 ? 4 : 3;
        if (m.C.empty()) m.C.assign(m.V.size() - 1, Rgba{200, 200, 200, 255});
        double hi = std::max({x[o], x[o + 1], x[o + 2]}), k = hi > 1.0001 ? 1 : 255;  // manche Programme schreiben 0..255
        Rgba c{0, 0, 0, 255};
        for (int i = 0; i < 3; i++) c[(size_t)i] = (uint8_t)std::clamp(x[o + i] * k + 0.5, 0.0, 255.0);
        m.C.push_back(c);
      } else if (!m.C.empty()) m.C.push_back({200, 200, 200, 255});
    } else if (w == "vt") {
      double u = 0, v = 0;
      s.num(u) && s.num(v);
      vt.push_back(Vec2f((float)u, (float)v));
    } else if (w == "vn" && cloud) {
      double x = 0, y = 0, z = 1;
      s.num(x) && s.num(y) && s.num(z);
      vn.push_back(Vec3f((float)x, (float)y, (float)z));
    } else if (w == "f") {
      poly.clear();
      long long a;
      while (s.integer(a)) {
        std::array<int, 2> c{-1, -1};
        long long v = a > 0 ? a - 1 : (long long)m.V.size() + a;
        c[0] = v >= 0 && v < (long long)m.V.size() ? (int)v : -1;
        if (s.p < s.e && *s.p == '/') {
          s.p++;
          if (s.p < s.e && *s.p != '/' && s.integer(a)) {
            v = a > 0 ? a - 1 : (long long)vt.size() + a;
            c[1] = v >= 0 && v < (long long)vt.size() ? (int)v : -1;
          }
          if (s.p < s.e && *s.p == '/') { s.p++; s.integer(a); }
        }
        poly.push_back(c);
      }
      for (size_t i = 1; i + 1 < poly.size(); i++) {
        m.F.push_back(Vec3i(poly[0][0], poly[i][0], poly[i + 1][0]));
        for (size_t k : {(size_t)0, i, i + 1}) { cornerUv.push_back(poly[k][1]); anyUv |= poly[k][1] >= 0; }
        faceMat.push_back(mat);
        anyMat |= mat >= 0;
      }
    } else if (w == "mtllib") {
      loadMtl(directory(path) + std::string(s.line()), mats, cm);
    } else if (w == "usemtl") {
      auto n = s.line();
      mat = -1;
      for (size_t i = 0; i < mats.size(); i++) if (mats[i].name == n) mat = (int)i;
    }
  }
  if (cloud) {
    cloud->P = std::move(m.V);
    cloud->C = std::move(m.C);
    if (vn.size() == cloud->P.size()) cloud->N = std::move(vn);
    return {};
  }
  if (anyMat && m.C.empty()) {
    size_t nF = m.F.size();
    cm.faceTex.assign(nF, -1);
    cm.hasColor.assign(nF, 0);
    cm.color.assign(3 * nF, Rgba{200, 200, 200, 255});
    if (anyUv) cm.uv.assign(3 * nF, Vec2f::Zero());
    bool kd = false;
    for (size_t i = 0; i < nF; i++) {
      int t = faceMat[i];
      if (t < 0) continue;
      bool uvOk = anyUv;
      for (size_t k = 0; k < 3; k++) { int u = cornerUv[3 * i + k]; if (u < 0) uvOk = false; else cm.uv[3 * i + k] = vt[(size_t)u]; }
      if (uvOk) cm.faceTex[i] = mats[(size_t)t].tex;
      cm.hasColor[i] = mats[(size_t)t].hasKd;
      kd |= mats[(size_t)t].hasKd && cm.faceTex[i] < 0;
      for (size_t k = 0; k < 3; k++) cm.color[3 * i + k] = mats[(size_t)t].kd;
    }
    if (kd || !cm.tex.empty()) {
      for (auto& t : m.F) if (t.minCoeff() < 0) t = Vec3i(0, 0, 0);  // ungültige Ecken: wird später verworfen
      if (!m.V.empty()) cm.apply(m);
    }
  }
  return m;
}

}  // namespace scany::io

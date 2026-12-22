// PLY: lesen (ASCII, binär LE/BE) mit beliebigen Eigenschaften, schreiben (binär LE oder ASCII).
#include <algorithm>
#include "geom/mesh_ops.h"
#include "geom/topology.h"
#include "io/textio.h"

namespace scany {
namespace io {

void savePly(const std::string& path, const Mesh& mIn, const ExportOptions& o, const Progress& p) {
  // PLY kennt keine allgemein verstandene Texturierung -> Textur wird in Eckpunktfarben eingebettet
  Mesh baked;
  const Mesh* mp = &mIn;
  if (o.colors && mIn.C.size() != mIn.V.size() && mIn.UV.size() == 3 * mIn.F.size() && mIn.texture) { baked = mIn; topo::bakeVertexColors(baked); mp = &baked; }
  const Mesh& m = *mp;
  Placement q{o.scale, o.zUp};
  size_t nV = m.V.size(), nF = m.F.size();
  bool N = m.N.size() == nV, C = o.colors && m.C.size() == nV;
  Out f(path);
  f.s("ply\nformat ").s(o.ascii ? "ascii" : "binary_little_endian").s(" 1.0\ncomment Scany, Einheit mm\nelement vertex ").i((long long)nV);
  f.s("\nproperty float x\nproperty float y\nproperty float z\n");
  if (N) f.s("property float nx\nproperty float ny\nproperty float nz\n");
  if (C) f.s("property uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar alpha\n");
  f.s("element face ").i((long long)nF).s("\nproperty list uchar int vertex_indices\nend_header\n");
  for (size_t i = 0; i < nV; i++) {
    if (i % 200000 == 0) report(p, 0.5f * i / nV, "Datei wird geschrieben");
    Vec3f v = q.pos(m.V[i]), n = N ? q.dir(m.N[i]) : v;
    if (o.ascii) {
      f.f(v.x()).c(' ').f(v.y()).c(' ').f(v.z());
      if (N) f.c(' ').f(n.x()).c(' ').f(n.y()).c(' ').f(n.z());
      if (C) for (size_t k = 0; k < 4; k++) f.c(' ').i(m.C[i][k]);
      f.c('\n');
    } else {
      f.raw(v.data(), 12);
      if (N) f.raw(n.data(), 12);
      if (C) f.raw(m.C[i].data(), 4);
    }
  }
  for (size_t i = 0; i < nF; i++) {
    if (i % 200000 == 0) report(p, 0.5f + 0.5f * i / nF, "Datei wird geschrieben");
    if (o.ascii) f.s("3 ").i(m.F[i][0]).c(' ').i(m.F[i][1]).c(' ').i(m.F[i][2]).c('\n');
    else { char b[13]; b[0] = 3; std::memcpy(b + 1, m.F[i].data(), 12); f.raw(b, 13); }
  }
  f.close();
}

namespace {
enum Type { I8, U8, I16, U16, I32, U32, F32, F64, Bad };
const int kSize[] = {1, 1, 2, 2, 4, 4, 4, 8, 0};
Type typeOf(std::string_view s) {
  if (s == "char" || s == "int8") return I8;
  if (s == "uchar" || s == "uint8") return U8;
  if (s == "short" || s == "int16") return I16;
  if (s == "ushort" || s == "uint16") return U16;
  if (s == "int" || s == "int32") return I32;
  if (s == "uint" || s == "uint32") return U32;
  if (s == "float" || s == "float32") return F32;
  if (s == "double" || s == "float64") return F64;
  return Bad;
}
struct Prop { std::string name; Type t = Bad, cnt = Bad; };  // cnt != Bad: Liste
struct Elem { std::string name; size_t n = 0; std::vector<Prop> props; };
struct Header {
  int fmt = 0;  // 0 ASCII, 1 LE, 2 BE
  std::vector<Elem> elems;
  std::string texture;
  const char* data = nullptr;
};

Header readHeader(const MappedFile& f) {
  Header h;
  Scan s{f.begin(), f.end()};
  if (s.line() != "ply") throw Error("Die Datei ist keine gültige PLY-Datei.");
  s.nextLine();
  bool end = false, fmt = false;
  for (; s.p < s.e && !end; s.nextLine()) {
    auto w = s.word();
    if (w == "format") {
      auto t = s.word();
      h.fmt = t == "ascii" ? 0 : t == "binary_little_endian" ? 1 : t == "binary_big_endian" ? 2 : -1;
      fmt = h.fmt >= 0;
    } else if (w == "comment") {
      auto k = s.word();
      if (k == "TextureFile") h.texture = std::string(s.line());
    } else if (w == "element") {
      Elem e;
      e.name = std::string(s.word());
      long long n = 0;
      if (!s.integer(n) || n < 0 || n > 400000000) throw Error("Die PLY-Datei hat einen ungültigen Kopf.");
      e.n = (size_t)n;
      h.elems.push_back(e);
    } else if (w == "property") {
      if (h.elems.empty()) throw Error("Die PLY-Datei hat einen ungültigen Kopf.");
      Prop q;
      auto t = s.word();
      if (t == "list") { q.cnt = typeOf(s.word()); t = s.word(); if (q.cnt == Bad) throw Error("Die PLY-Datei benutzt einen unbekannten Datentyp."); }
      q.t = typeOf(t);
      if (q.t == Bad) throw Error("Die PLY-Datei benutzt einen unbekannten Datentyp.");
      q.name = std::string(s.word());
      h.elems.back().props.push_back(q);
    } else if (w == "end_header") end = true;
  }
  if (!end || !fmt) throw Error("Die PLY-Datei hat einen ungültigen Kopf.");
  h.data = s.p;
  return h;
}

struct Reader {
  const char *p, *e;
  int fmt;
  bool ok = true;
  double get(Type t) {
    if (fmt == 0) {
      Scan s{p, e};
      s.skipSpace();
      double v = 0;
      if (!s.num(v)) ok = false;
      p = s.p;
      return v;
    }
    int n = kSize[t];
    if (e - p < n) { ok = false; p = e; return 0; }
    char b[8];
    if (fmt == 1) std::memcpy(b, p, (size_t)n);
    else for (int i = 0; i < n; i++) b[i] = p[n - 1 - i];
    p += n;
    switch (t) {
      case I8: return (int8_t)b[0];
      case U8: return (uint8_t)b[0];
      case I16: { int16_t v; std::memcpy(&v, b, 2); return v; }
      case U16: { uint16_t v; std::memcpy(&v, b, 2); return v; }
      case I32: { int32_t v; std::memcpy(&v, b, 4); return v; }
      case U32: { uint32_t v; std::memcpy(&v, b, 4); return v; }
      case F32: { float v; std::memcpy(&v, b, 4); return v; }
      default: { double v; std::memcpy(&v, b, 8); return v; }
    }
  }
};

// Bedeutung einer Eckpunkt-Eigenschaft: 0-2 xyz, 3-5 Normale, 6-9 rgba, 10 conf, 11-12 uv
int slotOf(const std::string& n) {
  static const std::pair<const char*, int> t[] = {
      {"x", 0}, {"y", 1}, {"z", 2}, {"nx", 3}, {"ny", 4}, {"nz", 5}, {"normal_x", 3}, {"normal_y", 4}, {"normal_z", 5},
      {"red", 6}, {"green", 7}, {"blue", 8}, {"alpha", 9}, {"r", 6}, {"g", 7}, {"b", 8}, {"a", 9},
      {"diffuse_red", 6}, {"diffuse_green", 7}, {"diffuse_blue", 8}, {"confidence", 10}, {"quality", 10},
      {"s", 11}, {"t", 12}, {"u", 11}, {"v", 12}, {"texture_u", 11}, {"texture_v", 12}};
  for (auto& q : t) if (n == q.first) return q.second;
  return -1;
}
}  // namespace

Mesh loadPly(const std::string& path, const Progress& p, PointCloud* cloud) {
  MappedFile f(path);
  Header h = readHeader(f);
  Reader r{h.data, f.end(), h.fmt};
  Mesh m;
  std::vector<float> conf;
  std::vector<Vec2f> vuv;
  std::vector<double> list, tc;
  bool faceSeen = false;
  for (auto& el : h.elems) {
    size_t minSize = 0;  // Plausibilität gegen riesige Kopfangaben
    for (auto& q : el.props) minSize += h.fmt ? (size_t)kSize[q.cnt != Bad ? q.cnt : q.t] : 2;
    size_t avail = (size_t)(f.end() - r.p);
    if (minSize && el.n > avail / minSize + 1) el.n = avail / minSize + 1;
    if (el.name == "vertex") {
      std::vector<int> slot;
      bool has[13] = {};
      for (auto& q : el.props) { int s = q.cnt == Bad ? slotOf(q.name) : -1; slot.push_back(s); if (s >= 0) has[s] = true; }
      if (!has[0] || !has[1] || !has[2]) throw Error("Die PLY-Datei enthält keine Punktkoordinaten.");
      bool N = has[3] && has[4] && has[5], C = has[6] && has[7] && has[8], W = has[10], U = has[11] && has[12];
      double cs[4] = {1, 1, 1, 1};
      for (size_t k = 0; k < slot.size(); k++)
        if (slot[k] >= 6 && slot[k] <= 9) { Type t = el.props[k].t; cs[slot[k] - 6] = t == F32 || t == F64 ? 255 : t == U16 ? 1 / 257.0 : 1; }
      m.V.reserve(el.n);
      for (size_t i = 0; i < el.n; i++) {
        if (i % 500000 == 0) report(p, 0.8f * (float)(r.p - f.begin()) / f.size(), "Datei wird gelesen");
        double v[13] = {0, 0, 0, 0, 0, 1, 200, 200, 200, 255 / cs[3], 0, 0, 0};
        for (size_t k = 0; k < slot.size(); k++) {
          auto& q = el.props[k];
          if (q.cnt != Bad) { double n = r.get(q.cnt); for (double j = 0; j < n && r.ok; j++) r.get(q.t); continue; }
          double x = r.get(q.t);
          if (slot[k] >= 0) v[slot[k]] = x;
        }
        if (!r.ok) break;  // abgeschnittene Datei: bis hierher Gelesenes verwenden
        m.V.push_back(Vec3f((float)v[0], (float)v[1], (float)v[2]));
        if (N) m.N.push_back(Vec3f((float)v[3], (float)v[4], (float)v[5]));
        if (C) { Rgba c; for (int k = 0; k < 4; k++) c[(size_t)k] = (uint8_t)std::clamp(v[6 + k] * cs[k] + 0.5, 0.0, 255.0); m.C.push_back(c); }
        if (W) conf.push_back((float)v[10]);
        if (U) vuv.push_back(Vec2f((float)v[11], (float)v[12]));
      }
    } else if ((el.name == "face" || el.name == "tristrips") && !cloud) {
      bool strips = el.name == "tristrips";
      faceSeen = true;
      m.F.reserve(m.F.size() + (strips ? 0 : el.n));
      std::vector<int> role;  // 1 Indizes, 2 Texturkoordinaten
      for (auto& q : el.props) role.push_back(q.cnt == Bad ? 0 : q.name == "vertex_indices" || q.name == "vertex_index" ? 1 : q.name == "texcoord" ? 2 : 0);
      bool T = std::find(role.begin(), role.end(), 2) != role.end();
      for (size_t i = 0; i < el.n && r.ok; i++) {
        if (i % 500000 == 0) report(p, 0.8f * (float)(r.p - f.begin()) / f.size(), "Datei wird gelesen");
        list.clear();
        tc.clear();
        for (size_t k = 0; k < role.size() && r.ok; k++) {
          auto& q = el.props[k];
          if (q.cnt == Bad) { r.get(q.t); continue; }
          double n = r.get(q.cnt);
          auto* dst = role[k] == 1 ? &list : role[k] == 2 ? &tc : nullptr;
          for (double j = 0; j < n && r.ok; j++) { double x = r.get(q.t); if (dst) dst->push_back(x); }
        }
        if (!r.ok) break;
        auto idx = [&](size_t k) { double x = list[k]; return x >= 0 && x < (double)m.V.size() ? (int)x : -1; };
        if (strips) {
          for (size_t k = 0, run = 0; k < list.size(); k++) {
            if (list[k] < 0) { run = 0; continue; }
            if (++run >= 3) m.F.push_back(run % 2 ? Vec3i(idx(k - 2), idx(k - 1), idx(k)) : Vec3i(idx(k - 1), idx(k - 2), idx(k)));
          }
          continue;
        }
        for (size_t k = 1; k + 1 < list.size(); k++) {
          m.F.push_back(Vec3i(idx(0), idx(k), idx(k + 1)));
          if (T) for (size_t c : {(size_t)0, k, k + 1}) m.UV.push_back(2 * c + 1 < tc.size() ? Vec2f((float)tc[2 * c], (float)tc[2 * c + 1]) : Vec2f(0, 0));
        }
      }
      if (T && m.UV.size() != 3 * m.F.size()) m.UV.clear();
    } else {
      for (size_t i = 0; i < el.n && r.ok; i++)
        for (auto& q : el.props) {
          if (q.cnt == Bad) { r.get(q.t); continue; }
          double n = r.get(q.cnt);
          for (double j = 0; j < n && r.ok; j++) r.get(q.t);
        }
    }
  }
  if (cloud) {
    cloud->P = std::move(m.V);
    cloud->N = std::move(m.N);
    cloud->C = std::move(m.C);
    cloud->conf = std::move(conf);
    return {};
  }
  if (!faceSeen || m.F.empty()) {
    if (!m.V.empty()) throw Error("Die Datei enthält nur Punkte und keine Flächen. Bitte als Punktwolke öffnen.");
    throw Error("Die PLY-Datei enthält keine Flächen.");
  }
  if (!h.texture.empty()) {
    auto img = loadTexture(directory(path) + h.texture);
    if (m.UV.empty() && vuv.size() == m.V.size())
      for (auto& t : m.F) for (int k = 0; k < 3; k++) m.UV.push_back(t[k] >= 0 ? vuv[(size_t)t[k]] : Vec2f(0, 0));
    if (img) m.texture = img;
  }
  if (!m.texture) m.UV.clear();
  return m;
}

}  // namespace io

bool plyIsPointCloud(const std::string& path) {
  io::MappedFile f(path);
  auto h = io::readHeader(f);
  bool pts = false;
  for (auto& e : h.elems) {
    if ((e.name == "face" || e.name == "tristrips") && e.n) return false;
    pts |= e.name == "vertex" && e.n;
  }
  return pts;
}

}  // namespace scany

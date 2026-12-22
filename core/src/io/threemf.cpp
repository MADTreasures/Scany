// 3MF: schreiben mit Farben (m:colorgroup) bzw. Textur (m:texture2d), lesen inkl. Komponenten, Transformationen und Einheiten.
#include <algorithm>
#include "base/log.h"
#include "geom/mesh_ops.h"
#include "geom/topology.h"
#include "io/textio.h"
#include "io/zip.h"

namespace scany::io {

void save3mf(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p) {
  Placement q{o.scale, o.zUp};
  size_t nV = m.V.size(), nF = m.F.size();
  bool tex = o.colors && m.UV.size() == 3 * nF && m.texture && !m.texture->empty();
  bool C = o.colors && !tex && m.C.size() == nV;
  std::string name = xmlEscape(o.name.empty() ? "Scany" : o.name);
  bool done = false;
  struct Guard { const std::string& p; bool& d; ~Guard() { if (!d) std::remove(p.c_str()); } } guard{path, done};
  ZipWriter z(path);
  std::string t = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n"
      " <Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n"
      " <Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n";
  if (tex) t += " <Default Extension=\"jpg\" ContentType=\"image/jpeg\"/>\n";
  t += "</Types>\n";
  z.add("[Content_Types].xml", t.data(), t.size());
  t = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n"
      " <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n</Relationships>\n";
  z.add("_rels/.rels", t.data(), t.size());
  if (tex) {
    t = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n"
        " <Relationship Target=\"/3D/Textures/texture.jpg\" Id=\"rel1\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dtexture\"/>\n</Relationships>\n";
    z.add("3D/_rels/3dmodel.model.rels", t.data(), t.size());
    auto jpg = jpegEncode(*m.texture, 92);
    if (jpg.empty()) throw Error("Die Textur konnte nicht gespeichert werden.");
    z.add("3D/Textures/texture.jpg", jpg.data(), jpg.size(), false);
  }
  z.begin("3D/3dmodel.model");
  std::string b;
  b.reserve(1 << 17);
  auto flush = [&](bool force) { if (force || b.size() > 100000) { z.write(b); b.clear(); } };
  auto num = [&](float v) { char s[40]; b.append(s, (size_t)(putFloat(s, v) - s)); };
  auto integer = [&](long long v) { char s[24]; b.append(s, (size_t)(std::to_chars(s, s + 24, v).ptr - s)); };
  b += "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model unit=\"millimeter\" xml:lang=\"de-DE\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"";
  if (tex || C) b += " xmlns:m=\"http://schemas.microsoft.com/3dmanufacturing/material/2015/02\"";
  b += ">\n <metadata name=\"Title\">" + name + "</metadata>\n <metadata name=\"Application\">Scany</metadata>\n <resources>\n";
  std::vector<uint32_t> colId;
  if (C) {
    // Farbpalette; bei sehr vielen Farben werden die untersten Bits verworfen, damit Slicer handhabbar bleiben
    std::vector<uint32_t> pal;
    auto key = [&](size_t v, int drop) {
      uint32_t r = 0;
      for (size_t k = 0; k < 3; k++) { uint32_t x = m.C[v][k] >> drop; r = r << 8 | (drop ? std::min(255u, x * 255 / (255u >> drop)) : x); }
      return r;
    };
    colId.resize(nV);
    for (int drop = 0; drop < 6; drop++) {
      for (size_t v = 0; v < nV; v++) colId[v] = key(v, drop);
      pal = colId;
      std::sort(pal.begin(), pal.end());
      pal.erase(std::unique(pal.begin(), pal.end()), pal.end());
      if (pal.size() <= 65536) break;
    }
    for (auto& c : colId) c = (uint32_t)(std::lower_bound(pal.begin(), pal.end(), c) - pal.begin());
    b += "  <m:colorgroup id=\"2\">\n";
    for (uint32_t c : pal) { char s[48]; std::snprintf(s, sizeof s, "   <m:color color=\"#%06XFF\"/>\n", c); b += s; flush(false); }
    b += "  </m:colorgroup>\n";
  }
  if (tex) {
    b += "  <m:texture2d id=\"3\" path=\"/3D/Textures/texture.jpg\" contenttype=\"image/jpeg\" tilestyleu=\"clamp\" tilestylev=\"clamp\"/>\n  <m:texture2dgroup id=\"2\" texid=\"3\">\n";
    for (auto& u : m.UV) { b += "   <m:tex2coord u=\""; num(u.x()); b += "\" v=\""; num(u.y()); b += "\"/>\n"; flush(false); }
    b += "  </m:texture2dgroup>\n";
  }
  b += "  <object id=\"1\" name=\"" + name + "\" type=\"model\"";
  if (tex || C) b += " pid=\"2\" pindex=\"0\"";
  b += ">\n   <mesh>\n    <vertices>\n";
  for (size_t v = 0; v < nV; v++) {
    if (v % 200000 == 0) report(p, 0.4f * v / nV, "Datei wird geschrieben");
    Vec3f x = q.pos(m.V[v]);
    b += "     <vertex x=\""; num(x.x()); b += "\" y=\""; num(x.y()); b += "\" z=\""; num(x.z()); b += "\"/>\n";
    flush(false);
  }
  b += "    </vertices>\n    <triangles>\n";
  for (size_t f = 0; f < nF; f++) {
    if (f % 200000 == 0) report(p, 0.4f + 0.6f * f / nF, "Datei wird geschrieben");
    auto& a = m.F[f];
    if (a[0] == a[1] || a[1] == a[2] || a[0] == a[2]) continue;  // laut Spezifikation verboten
    b += "     <triangle v1=\""; integer(a[0]); b += "\" v2=\""; integer(a[1]); b += "\" v3=\""; integer(a[2]);
    if (tex || C) {
      b += "\" pid=\"2";
      for (int k = 0; k < 3; k++) { b += k == 0 ? "\" p1=\"" : k == 1 ? "\" p2=\"" : "\" p3=\""; integer(tex ? (long long)(3 * f) + k : colId[(size_t)a[k]]); }
    }
    b += "\"/>\n";
    flush(false);
  }
  b += "    </triangles>\n   </mesh>\n  </object>\n </resources>\n <build>\n  <item objectid=\"1\"/>\n </build>\n</model>\n";
  flush(true);
  z.end();
  z.finish();
  done = true;
}

// ---- Lesen ----------------------------------------------------------------------------------
namespace {

/// Minimaler XML-Leser: liefert nur Start-/End-Tags mit Attributen; Text, Kommentare, CDATA und PIs werden übersprungen.
struct Xml {
  const char *p, *e;
  std::string_view name;                                            // ohne Namensraum-Präfix
  std::vector<std::pair<std::string_view, std::string_view>> attr;  // Namen ohne Präfix
  bool close = false, selfClose = false;
  static std::string_view local(std::string_view s) { size_t c = s.rfind(':'); return c == s.npos ? s : s.substr(c + 1); }
  static bool sp(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }
  bool skipTo(std::string_view t) {
    std::string_view r(p, (size_t)(e - p));
    size_t i = r.find(t);
    p = i == r.npos ? e : p + i + t.size();
    return i != r.npos;
  }
  bool next() {
    for (;;) {
      const void* q = p < e ? std::memchr(p, '<', (size_t)(e - p)) : nullptr;
      if (!q) return false;
      p = (const char*)q + 1;
      std::string_view r(p, (size_t)(e - p));
      if (r.substr(0, 3) == "!--") { if (!skipTo("-->")) return false; continue; }
      if (r.substr(0, 8) == "![CDATA[") { if (!skipTo("]]>")) return false; continue; }
      if (!r.empty() && (r[0] == '?' || r[0] == '!')) { if (!skipTo(">")) return false; continue; }
      break;
    }
    attr.clear();
    selfClose = false;
    close = p < e && *p == '/';
    if (close) p++;
    const char* s = p;
    while (p < e && !sp(*p) && *p != '>' && *p != '/') p++;
    name = local({s, (size_t)(p - s)});
    for (;;) {
      while (p < e && sp(*p)) p++;
      if (p >= e) return false;
      if (*p == '>') { p++; return true; }
      if (*p == '/') { p++; selfClose = true; continue; }
      s = p;
      while (p < e && *p != '=' && !sp(*p) && *p != '>' && *p != '/') p++;
      std::string_view n = local({s, (size_t)(p - s)});
      while (p < e && sp(*p)) p++;
      if (p >= e || *p != '=') { if (p == s) p++; continue; }
      p++;
      while (p < e && sp(*p)) p++;
      if (p >= e || (*p != '"' && *p != '\'')) continue;
      char quote = *p++;
      s = p;
      const void* q = std::memchr(p, quote, (size_t)(e - p));
      if (!q) { p = e; return false; }
      attr.push_back({n, {s, (size_t)((const char*)q - s)}});
      p = (const char*)q + 1;
    }
  }
  std::string_view get(std::string_view n) const { for (auto& a : attr) if (a.first == n) return a.second; return {}; }
  long long integer(std::string_view n, long long def) const { auto v = get(n); Scan s{v.data(), v.data() + v.size()}; long long r; return s.integer(r) ? r : def; }
  double num(std::string_view n, double def) const { auto v = get(n); Scan s{v.data(), v.data() + v.size()}; double r; return s.num(r) ? r : def; }
};

struct Component { long long id; std::string path; Eigen::Affine3f T; };
struct Object {
  std::string path;
  long long id = 0;
  Mesh m;
  std::vector<std::array<int, 4>> prop;  // je Dreieck: pid, p1..p3 (-1 = keine)
  std::vector<Component> comps;
  bool built = false;
};
struct PropGroup {
  std::string path;
  long long id;
  std::vector<Rgba> color;  // Farbgruppe oder Basismaterialien
  std::vector<Vec2f> uv;    // Texturgruppe
  long long texId = -1;
};
struct Tex { std::string path; long long id; std::string file; };

Eigen::Affine3f matrix(std::string_view s) {
  Eigen::Affine3f T = Eigen::Affine3f::Identity();
  if (s.empty()) return T;
  Scan q{s.data(), s.data() + s.size()};
  double v[12];
  for (double& x : v) if (!q.num(x)) return T;
  for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) T.linear()(r, c) = (float)v[3 * c + r]; T.translation()[r] = (float)v[9 + r]; }
  return T;
}
Rgba hexColor(std::string_view s) {
  Rgba c{200, 200, 200, 255};
  if (s.size() < 7 || s[0] != '#') return c;
  auto h = [](char x) { return x >= '0' && x <= '9' ? x - '0' : x >= 'a' && x <= 'f' ? x - 'a' + 10 : x >= 'A' && x <= 'F' ? x - 'A' + 10 : 0; };
  for (size_t k = 0; k < 4 && 2 + 2 * k < s.size(); k++) c[k] = (uint8_t)(h(s[1 + 2 * k]) * 16 + h(s[2 + 2 * k]));
  return c;
}

struct Package {
  ZipReader zip;
  std::vector<Object> objs;
  std::vector<PropGroup> groups;
  std::vector<Tex> texs;
  std::vector<std::pair<std::string, std::shared_ptr<ImageU8>>> images;
  std::vector<Component> items;
  std::vector<std::string> parsed;
  explicit Package(const std::string& path) : zip(path) {}

  static std::string key(std::string_view p) { std::string s(p); while (!s.empty() && s[0] == '/') s.erase(0, 1); return s; }

  // Einheitenfaktor nach mm wird direkt auf die Koordinaten angewendet
  void parse(const std::string& part, bool root) {
    if (std::find(parsed.begin(), parsed.end(), part) != parsed.end()) return;
    parsed.push_back(part);
    std::vector<uint8_t> data = zip.read(part);
    Xml x{(const char*)data.data(), (const char*)data.data() + data.size(), {}, {}};
    float unit = 1;
    Object* ob = nullptr;
    PropGroup* gr = nullptr;
    long long pid = -1, pidx = 0;
    std::vector<std::string> more;
    while (x.next()) {
      auto n = x.name;
      if (x.close) { if (n == "object") ob = nullptr; continue; }
      if (n == "vertex" && ob) {
        ob->m.V.push_back(unit * Vec3f((float)x.num("x", NAN), (float)x.num("y", NAN), (float)x.num("z", NAN)));
      } else if (n == "triangle" && ob) {
        ob->m.F.push_back(Vec3i((int)x.integer("v1", -1), (int)x.integer("v2", -1), (int)x.integer("v3", -1)));
        std::array<int, 4> q{-1, -1, -1, -1};
        long long tp = x.integer("pid", -1), p1 = x.integer("p1", -1);
        if (p1 >= 0) { q[0] = (int)(tp >= 0 ? tp : pid); q[1] = (int)p1; q[2] = (int)x.integer("p2", p1); q[3] = (int)x.integer("p3", p1); }
        else if (pid >= 0) q = {(int)pid, (int)pidx, (int)pidx, (int)pidx};
        ob->prop.push_back(q);
      } else if (n == "model") {
        auto u = x.get("unit");
        unit = u == "micron" ? 0.001f : u == "centimeter" ? 10.f : u == "inch" ? 25.4f : u == "foot" ? 304.8f : u == "meter" ? 1000.f : 1.f;
      } else if (n == "object") {
        objs.emplace_back();
        ob = &objs.back();
        ob->path = part;
        ob->id = x.integer("id", -1);
        pid = x.integer("pid", -1);
        pidx = x.integer("pindex", 0);
        if (x.selfClose) ob = nullptr;
      } else if (n == "component" || (n == "item" && root)) {
        Component c;
        c.id = x.integer("objectid", -1);
        c.path = x.get("path").empty() ? part : key(x.get("path"));
        c.T = matrix(x.get("transform"));
        c.T.translation() *= unit;
        if (c.path != part) more.push_back(c.path);
        if (n == "item") items.push_back(c); else if (ob) ob->comps.push_back(c);
      } else if (n == "colorgroup" || n == "basematerials" || n == "texture2dgroup") {
        groups.push_back({part, x.integer("id", -1), {}, {}, x.integer("texid", -1)});
        gr = &groups.back();
      } else if (n == "color" && gr) gr->color.push_back(hexColor(x.get("color")));
      else if (n == "base" && gr) gr->color.push_back(hexColor(x.get("displaycolor")));
      else if (n == "tex2coord" && gr) gr->uv.push_back(Vec2f((float)x.num("u", 0), (float)x.num("v", 0)));
      else if (n == "texture2d") texs.push_back({part, x.integer("id", -1), key(x.get("path"))});
    }
    data = {};
    for (auto& s : more) if (zip.has(s)) parse(s, false);
  }
  const PropGroup* group(const std::string& part, long long id) const { for (auto& g : groups) if (g.id == id && g.path == part) return &g; return nullptr; }
  int image(const std::string& part, long long id) {
    for (auto& t : texs) if (t.id == id && t.path == part) {
      for (size_t i = 0; i < images.size(); i++) if (images[i].first == t.file) return (int)i;
      std::shared_ptr<ImageU8> img;
      if (zip.has(t.file)) {
        auto d = zip.read(t.file);
        ImageU8 q = jpegDecode(d.data(), d.size(), 3);
        if (!q.empty()) img = std::make_shared<ImageU8>(std::move(q));
        else LOGW("3mf", "Textur %s ist kein JPEG und wird ausgelassen", t.file.c_str());
      }
      images.push_back({t.file, img});
      return (int)images.size() - 1;
    }
    return -1;
  }
  void material(Object& o) {
    if (o.built) return;
    o.built = true;
    bool any = false;
    for (auto& q : o.prop) any |= q[0] >= 0;
    if (!any || o.m.V.empty()) { o.prop = {}; return; }
    size_t nF = o.m.F.size();
    CornerMaterial cm;
    cm.faceTex.assign(nF, -1);
    cm.hasColor.assign(nF, 0);
    cm.uv.assign(3 * nF, Vec2f::Zero());
    cm.color.assign(3 * nF, Rgba{200, 200, 200, 255});
    const PropGroup* g = nullptr;
    int last = -1, img = -1;
    for (size_t f = 0; f < nF; f++) {
      auto& q = o.prop[f];
      if (q[0] < 0) continue;
      if (q[0] != last) { last = q[0]; g = group(o.path, last); img = g && !g->uv.empty() ? image(o.path, g->texId) : -1; }
      if (!g) continue;
      for (size_t k = 0; k < 3; k++) {
        size_t i = (size_t)q[k + 1];
        if (img >= 0 && i < g->uv.size()) { cm.uv[3 * f + k] = g->uv[i]; cm.faceTex[f] = img; }
        else if (i < g->color.size()) { cm.color[3 * f + k] = g->color[i]; cm.hasColor[f] = 1; }
      }
    }
    for (auto& t : images) cm.tex.push_back(t.second);
    int nV = (int)o.m.V.size();
    for (auto& t : o.m.F) for (int k = 0; k < 3; k++) if (t[k] < 0 || t[k] >= nV) { t = Vec3i(0, 0, 0); break; }
    cm.apply(o.m);
    o.prop = {};
  }
  void add(Mesh& out, const Component& c, const Eigen::Affine3f& T, int depth) {
    if (depth > 16) return;
    for (size_t i = 0; i < objs.size(); i++) {
      if (objs[i].id != c.id || objs[i].path != c.path) continue;
      Eigen::Affine3f W = T * c.T;
      if (!objs[i].m.F.empty()) {
        material(objs[i]);
        Mesh q = objs[i].m;
        transform(q, W);
        append(out, q);
        if (out.F.size() > 60000000) throw Error("Die 3MF-Datei ist zu groß.");
      }
      for (auto& k : objs[i].comps) add(out, k, W, depth + 1);
      return;
    }
  }
};
}  // namespace

Mesh load3mf(const std::string& path, const Progress& p) {
  Package k(path);
  // Hauptteil über die Beziehungsdatei suchen, sonst Standardname
  std::string main;
  if (k.zip.has("_rels/.rels")) {
    auto d = k.zip.read("_rels/.rels");
    Xml x{(const char*)d.data(), (const char*)d.data() + d.size(), {}, {}};
    while (x.next()) if (x.name == "Relationship" && x.get("Type").find("/3dmodel") != std::string_view::npos) { main = Package::key(x.get("Target")); break; }
  }
  if (main.empty() || !k.zip.has(main)) {
    main.clear();
    for (auto& n : k.zip.names()) if (n.size() > 6 && n.substr(n.size() - 6) == ".model") { main = n; if (n == "3d/3dmodel.model") break; }
  }
  if (main.empty()) throw Error("Die 3MF-Datei enthält kein Modell.");
  report(p, 0.1f, "Datei wird gelesen");
  k.parse(main, true);
  report(p, 0.7f, "Datei wird gelesen");
  Mesh m;
  Eigen::Affine3f I = Eigen::Affine3f::Identity();
  for (auto& c : k.items) k.add(m, c, I, 0);
  if (m.F.empty()) for (auto& o : k.objs) if (!o.m.F.empty()) { k.material(o); append(m, o.m); }  // fehlender build-Abschnitt
  return m;
}

}  // namespace scany::io

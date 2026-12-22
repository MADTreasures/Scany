// STL binär und ASCII.
#include "base/parallel.h"
#include "geom/mesh_ops.h"
#include "io/textio.h"

namespace scany::io {

void saveStl(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p) {
  Placement q{o.scale, o.zUp};
  Out f(path);
  auto normal = [](const Vec3f& a, const Vec3f& b, const Vec3f& c) {
    Vec3f n = (b - a).cross(c - a);
    float l = n.norm();
    return l > 0 ? Vec3f(n / l) : Vec3f(Vec3f::Zero());
  };
  size_t nF = m.F.size();
  const size_t chunk = 65536;
  if (o.ascii) {
    std::string name;
    for (char c : o.name) name += (unsigned char)c < 33 ? '_' : c;
    f.s("solid ").s(name).c('\n');
    for (size_t i = 0; i < nF; i++) {
      if (i % chunk == 0) report(p, (float)i / nF, "Datei wird geschrieben");
      Vec3f v[3];
      for (int k = 0; k < 3; k++) v[k] = q.pos(m.V[(size_t)m.F[i][k]]);
      Vec3f n = normal(v[0], v[1], v[2]);
      f.s("facet normal ").f(n.x()).c(' ').f(n.y()).c(' ').f(n.z()).s("\nouter loop\n");
      for (auto& x : v) f.s("vertex ").f(x.x()).c(' ').f(x.y()).c(' ').f(x.z()).c('\n');
      f.s("endloop\nendfacet\n");
    }
    f.s("endsolid ").s(name).c('\n');
  } else {
    char head[80] = "Scany binary STL, unit mm";  // darf nicht mit "solid" beginnen
    f.raw(head, 80);
    f.bin((uint32_t)nF);
    std::vector<char> buf(chunk * 50);
    for (size_t s = 0; s < nF; s += chunk) {
      report(p, (float)s / nF, "Datei wird geschrieben");
      size_t n = std::min(chunk, nF - s);
      parallelFor(n, 4096, [&](size_t i) {
        float d[12];
        Vec3f v[3];
        for (int k = 0; k < 3; k++) { v[k] = q.pos(m.V[(size_t)m.F[s + i][k]]); std::memcpy(d + 3 + 3 * k, v[k].data(), 12); }
        std::memcpy(d, normal(v[0], v[1], v[2]).eval().data(), 12);
        std::memcpy(&buf[i * 50], d, 48);
        buf[i * 50 + 48] = buf[i * 50 + 49] = 0;
      });
      f.raw(buf.data(), n * 50);
    }
  }
  f.close();
}

Mesh loadStl(const std::string& path, const Progress& p) {
  MappedFile f(path);
  Mesh m;
  uint32_t cnt = 0;
  if (f.size() >= 84) std::memcpy(&cnt, f.begin() + 80, 4);
  bool solid = f.size() >= 5 && std::memcmp(f.begin(), "solid", 5) == 0;
  // Viele Programme schreiben auch binär "solid" -> Dateigröße und Schlüsselwort entscheiden
  std::string_view head(f.begin(), std::min<size_t>(f.size(), 2048));
  bool ascii = solid && f.size() != 84 + 50 * (uint64_t)cnt && (head.find("facet") != head.npos || head.find("endsolid") != head.npos);
  if (ascii) {
    std::vector<Vec3f> v;
    size_t line = 0;
    for (Scan s{f.begin(), f.end()}; s.p < s.e; s.nextLine()) {
      if (++line % 500000 == 0) report(p, 0.8f * (float)(s.p - f.begin()) / f.size(), "Datei wird gelesen");
      auto w = s.word();
      if (w == "vertex" || w == "VERTEX") {
        double x = NAN, y = NAN, z = NAN;
        s.num(x) && s.num(y) && s.num(z);
        v.push_back(Vec3f((float)x, (float)y, (float)z));
      } else if (w == "endloop" || w == "ENDLOOP" || w == "endfacet") {
        for (size_t i = 1; i + 1 < v.size(); i++) {
          int b = (int)m.V.size();
          m.V.insert(m.V.end(), {v[0], v[i], v[i + 1]});
          m.F.push_back(Vec3i(b, b + 1, b + 2));
        }
        v.clear();
      }
    }
  } else {
    if (f.size() < 84) throw Error("Die Datei ist keine gültige STL-Datei.");
    size_t n = std::min<size_t>(cnt, (f.size() - 84) / 50);  // abgeschnittene Dateien so weit wie möglich lesen
    if (!n) throw Error("Die STL-Datei enthält keine Flächen oder ist beschädigt.");
    if (n > 40000000) throw Error("Die STL-Datei ist zu groß.");
    m.V.resize(n * 3);
    m.F.resize(n);
    const char* d = f.begin() + 84;
    parallelFor(n, 16384, [&](size_t i) {
      std::memcpy(static_cast<void*>(&m.V[3 * i]), d + 50 * i + 12, 36);
      int b = (int)(3 * i);
      m.F[i] = Vec3i(b, b + 1, b + 2);
    });
  }
  report(p, 0.8f, "Eckpunkte werden verbunden");
  weldVertices(m, 0);
  return m;
}

}  // namespace scany::io

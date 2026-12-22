// Formatwahl, Punktwolken-Dateien und gemeinsame Helfer.
#include "io/mesh_io.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <algorithm>
#include "geom/mesh_ops.h"
#include "geom/topology.h"
#include "io/textio.h"

namespace scany {
namespace io {

MappedFile::MappedFile(const std::string& path) {
  int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  struct stat st;
  if (fd < 0 || fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
    if (fd >= 0) ::close(fd);
    throw Error("Datei kann nicht geöffnet werden: " + path);
  }
  n_ = (size_t)st.st_size;
  if (n_) {
    void* q = ::mmap(nullptr, n_, PROT_READ, MAP_PRIVATE, fd, 0);
    ::close(fd);
    if (q == MAP_FAILED) { n_ = 0; throw Error("Datei kann nicht gelesen werden: " + path); }
    p_ = (const char*)q;
  } else {
    ::close(fd);
    throw Error("Die Datei ist leer: " + path);
  }
}
MappedFile::~MappedFile() { if (p_) ::munmap(const_cast<char*>(p_), n_); }

Out::Out(const std::string& path) : path_(path), f_(std::fopen(path.c_str(), "wb")) {
  if (!f_) throw Error("Datei kann nicht geschrieben werden: " + path);
  b_.reserve(1 << 18);
}
Out::~Out() {
  if (f_) { std::fclose(f_); std::remove(path_.c_str()); }
}
void Out::flush() {
  if (!b_.empty() && std::fwrite(b_.data(), 1, b_.size(), f_) != b_.size()) throw Error("Schreibfehler – ist genug Speicherplatz frei?");
  b_.clear();
}
void Out::raw(const void* d, size_t n) {
  if (n > (1 << 17) || b_.size() + n > (1 << 18)) flush();
  if (n > (1 << 17)) {
    if (std::fwrite(d, 1, n, f_) != n) throw Error("Schreibfehler – ist genug Speicherplatz frei?");
    return;
  }
  b_.insert(b_.end(), (const char*)d, (const char*)d + n);
}
Out& Out::f(float v) { char t[40]; raw(t, (size_t)(putFloat(t, v) - t)); return *this; }
Out& Out::i(long long v) { char t[24]; raw(t, (size_t)(std::to_chars(t, t + 24, v).ptr - t)); return *this; }
void Out::close() {
  flush();
  FILE* f = f_;
  if (std::fflush(f) != 0) throw Error("Schreibfehler – ist genug Speicherplatz frei?");
  f_ = nullptr;
  if (std::fclose(f) != 0) { std::remove(path_.c_str()); throw Error("Schreibfehler – ist genug Speicherplatz frei?"); }
}

bool Scan::num(double& v) {
  while (p < e && (blank(*p) || *p == ',' || *p == ';')) p++;
  if (p >= e) return false;
  const char* q = p;
  bool neg = false;
  if (*q == '+' || *q == '-') neg = *q++ == '-';
  if (q < e && (*q == 'n' || *q == 'N' || *q == 'i' || *q == 'I')) {  // nan, inf
    bool isInf = *q == 'i' || *q == 'I';
    while (q < e && !blank(*q) && *q != '\n') q++;
    p = q;
    v = isInf ? (neg ? -INFINITY : INFINITY) : NAN;
    return true;
  }
  uint64_t m = 0;
  int ex = 0, digits = 0;
  bool any = false;
  for (; q < e && *q >= '0' && *q <= '9'; q++) { any = true; if (digits < 18) { m = m * 10 + (uint64_t)(*q - '0'); digits += m != 0; } else ex++; }
  if (q < e && *q == '.') for (q++; q < e && *q >= '0' && *q <= '9'; q++) { any = true; if (digits < 18) { m = m * 10 + (uint64_t)(*q - '0'); digits += m != 0; ex--; } }
  if (!any) return false;
  if (q < e && (*q == 'e' || *q == 'E')) {
    const char* r = q + 1;
    bool en = false;
    if (r < e && (*r == '+' || *r == '-')) en = *r++ == '-';
    if (r < e && *r >= '0' && *r <= '9') {
      int x = 0;
      for (; r < e && *r >= '0' && *r <= '9'; r++) if (x < 10000) x = x * 10 + (*r - '0');
      ex += en ? -x : x;
      q = r;
    }
  }
  static const double pw[] = {1, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22};
  double d = (double)m;
  if (m) d = ex >= 0 && ex <= 22 ? d * pw[ex] : ex < 0 && ex >= -22 ? d / pw[-ex] : d * std::pow(10.0, ex);
  v = neg ? -d : d;
  p = q;
  return true;
}
bool Scan::integer(long long& v) {
  skipBlank();
  const char* q = p;
  bool neg = false;
  if (q < e && (*q == '+' || *q == '-')) neg = *q++ == '-';
  if (q >= e || *q < '0' || *q > '9') return false;
  long long r = 0;
  for (; q < e && *q >= '0' && *q <= '9'; q++) if (r < (1ll << 58)) r = r * 10 + (*q - '0');
  v = neg ? -r : r;
  p = q;
  return true;
}

std::string extension(const std::string& path) {
  size_t d = path.find_last_of('.'), s = path.find_last_of('/');
  if (d == std::string::npos || (s != std::string::npos && d < s)) return "";
  std::string e = path.substr(d);
  for (char& c : e) c = (char)std::tolower((unsigned char)c);
  return e;
}
std::string directory(const std::string& path) { size_t s = path.find_last_of('/'); return s == std::string::npos ? "" : path.substr(0, s + 1); }
std::string stem(const std::string& path) {
  std::string n = path.substr(directory(path).size());
  size_t d = n.find_last_of('.');
  return d == std::string::npos || d == 0 ? n : n.substr(0, d);
}
std::shared_ptr<ImageU8> loadTexture(const std::string& path) {
  try {
    MappedFile f(path);
    ImageU8 i = jpegDecode((const uint8_t*)f.begin(), f.size(), 3);
    if (!i.empty()) return std::make_shared<ImageU8>(std::move(i));
  } catch (const Error&) {}
  return nullptr;
}
std::string xmlEscape(const std::string& s) {
  std::string r;
  for (char c : s) {
    if (c == '&') r += "&amp;"; else if (c == '<') r += "&lt;"; else if (c == '>') r += "&gt;"; else if (c == '"') r += "&quot;";
    else if ((unsigned char)c < 32) r += ' '; else r += c;
  }
  return r;
}

void CornerMaterial::apply(Mesh& m) const {
  size_t nF = m.F.size();
  bool anyT = false, allSame = !tex.empty(), anyC = false;
  int first = -1;
  for (size_t f = 0; f < nF; f++) {
    int t = f < faceTex.size() ? faceTex[f] : -1;
    if (t >= 0 && !tex[(size_t)t]) t = -1;
    if (t >= 0) { anyT = true; if (first < 0) first = t; }
    if (t != first || t < 0) allSame = false;
    anyC |= f < hasColor.size() && hasColor[f];
  }
  if (anyT && allSame && uv.size() == 3 * nF) { m.UV = uv; m.texture = tex[(size_t)first]; return; }
  if (!anyT && !anyC) return;
  // mehrere Texturen/Materialien -> Farben je Eckpunkt mitteln
  std::vector<std::array<uint32_t, 4>> s(m.V.size(), {0, 0, 0, 0});
  for (size_t f = 0; f < nF; f++) {
    int t = f < faceTex.size() ? faceTex[f] : -1;
    if (t >= 0 && !tex[(size_t)t]) t = -1;
    bool c = f < hasColor.size() && hasColor[f];
    if (t < 0 && !c) continue;
    for (int i = 0; i < 3; i++) {
      Rgba q;
      if (t >= 0) { Vec2f u = uv[3 * f + i]; for (int k = 0; k < 2; k++) if (u[k] < 0 || u[k] > 1) u[k] -= std::floor(u[k]); q = topo::sampleTexture(*tex[(size_t)t], u); }
      else q = color[3 * f + i];
      auto& a = s[(size_t)m.F[f][i]];
      for (int k = 0; k < 3; k++) a[(size_t)k] += q[(size_t)k];
      a[3]++;
    }
  }
  m.C.assign(m.V.size(), Rgba{200, 200, 200, 255});
  for (size_t v = 0; v < s.size(); v++) if (s[v][3]) for (size_t k = 0; k < 3; k++) m.C[v][k] = (uint8_t)((s[v][k] + s[v][3] / 2) / s[v][3]);
}

namespace {
PointCloud loadXyz(const std::string& path) {
  MappedFile f(path);
  PointCloud c;
  int cols = 0;
  std::vector<std::array<float, 6>> ex;
  for (Scan s{f.begin(), f.end()}; s.p < s.e; s.nextLine()) {
    double v[9];
    int n = 0;
    while (n < 9 && s.num(v[n])) n++;
    if (n < 3 || !std::isfinite(v[0] + v[1] + v[2])) continue;  // Kopfzeilen, Kommentare
    if (!cols) cols = n >= 9 ? 9 : n >= 6 ? 6 : 3;
    c.P.push_back(Vec3f((float)v[0], (float)v[1], (float)v[2]));
    if (cols > 3) {
      std::array<float, 6> a{};
      for (int k = 3; k < std::min(n, cols); k++) a[(size_t)k - 3] = (float)v[k];
      ex.push_back(a);
    }
  }
  if (c.P.empty()) throw Error("Die Datei enthält keine Punkte.");
  // Normalen haben Länge 1, sonst sind es Farben (0..255)
  for (int g = 0; g < (cols - 3) / 3; g++) {
    size_t unit = 0, step = std::max<size_t>(1, ex.size() / 1000), cnt = 0;
    for (size_t i = 0; i < ex.size(); i += step, cnt++) { Vec3f t(ex[i][(size_t)g * 3], ex[i][(size_t)g * 3 + 1], ex[i][(size_t)g * 3 + 2]); unit += std::fabs(t.norm() - 1) < 0.02f; }
    if (unit * 10 > cnt * 9 && c.N.empty()) { for (auto& a : ex) c.N.push_back(Vec3f(a[(size_t)g * 3], a[(size_t)g * 3 + 1], a[(size_t)g * 3 + 2])); }
    else if (c.C.empty()) for (auto& a : ex) { Rgba q{0, 0, 0, 255}; for (size_t k = 0; k < 3; k++) q[k] = (uint8_t)std::clamp(a[(size_t)g * 3 + k] + 0.5f, 0.f, 255.f); c.C.push_back(q); }
  }
  return c;
}
}  // namespace
}  // namespace io
using namespace io;

void saveMesh(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p) {
  if (m.empty()) throw Error("Es ist kein Modell zum Exportieren vorhanden.");
  if (!(o.scale > 0) || !std::isfinite(o.scale)) throw Error("Ungültiger Maßstab für den Export.");
  report(p, 0, "Datei wird geschrieben");
  std::string e = extension(path);
  if (e == ".stl") saveStl(path, m, o, p);
  else if (e == ".obj") saveObj(path, m, o, p);
  else if (e == ".ply") savePly(path, m, o, p);
  else if (e == ".3mf") save3mf(path, m, o, p);
  else throw Error("Unbekanntes Dateiformat „" + e + "“. Möglich sind STL, OBJ, PLY und 3MF.");
  report(p, 1, "Datei geschrieben");
}

Mesh loadMesh(const std::string& path, const Progress& p) {
  report(p, 0, "Datei wird gelesen");
  std::string e = extension(path);
  Mesh m;
  if (e == ".stl") m = loadStl(path, p);
  else if (e == ".obj") m = loadObj(path, p);
  else if (e == ".ply") m = loadPly(path, p);
  else if (e == ".3mf") m = load3mf(path, p);
  else throw Error("Unbekanntes Dateiformat „" + e + "“. Möglich sind STL, OBJ, PLY und 3MF.");
  topo::dropInvalid(m);
  compact(m);
  if (m.F.empty()) throw Error("Die Datei enthält keine Flächen.");
  report(p, 1, "Datei gelesen");
  return m;
}

void savePointCloud(const std::string& path, const PointCloud& c, const ExportOptions& o) {
  if (c.empty()) throw Error("Es ist keine Punktwolke zum Exportieren vorhanden.");
  std::string e = extension(path);
  Placement q{o.scale, o.zUp};
  bool N = c.N.size() == c.P.size(), C = o.colors && c.C.size() == c.P.size(), W = c.conf.size() == c.P.size();
  if (e == ".ply") {
    Out f(path);
    f.s("ply\nformat ").s(o.ascii ? "ascii" : "binary_little_endian").s(" 1.0\ncomment Scany\nelement vertex ").i((long long)c.P.size());
    f.s("\nproperty float x\nproperty float y\nproperty float z\n");
    if (N) f.s("property float nx\nproperty float ny\nproperty float nz\n");
    if (C) f.s("property uchar red\nproperty uchar green\nproperty uchar blue\n");
    if (W) f.s("property float confidence\n");
    f.s("end_header\n");
    for (size_t i = 0; i < c.P.size(); i++) {
      Vec3f v = q.pos(c.P[i]), n = N ? q.dir(c.N[i]) : v;
      if (o.ascii) {
        f.f(v.x()).c(' ').f(v.y()).c(' ').f(v.z());
        if (N) f.c(' ').f(n.x()).c(' ').f(n.y()).c(' ').f(n.z());
        if (C) f.c(' ').i(c.C[i][0]).c(' ').i(c.C[i][1]).c(' ').i(c.C[i][2]);
        if (W) f.c(' ').f(c.conf[i]);
        f.c('\n');
      } else {
        f.raw(v.data(), 12);
        if (N) f.raw(n.data(), 12);
        if (C) f.raw(c.C[i].data(), 3);
        if (W) f.bin(c.conf[i]);
      }
    }
    f.close();
  } else if (e == ".xyz" || e == ".obj") {
    bool obj = e == ".obj";
    Out f(path);
    if (obj) f.s("# Scany\n");
    for (size_t i = 0; i < c.P.size(); i++) {
      Vec3f v = q.pos(c.P[i]);
      if (obj) f.s("v ");
      f.f(v.x()).c(' ').f(v.y()).c(' ').f(v.z());
      if (N && !obj) { Vec3f n = q.dir(c.N[i]); f.c(' ').f(n.x()).c(' ').f(n.y()).c(' ').f(n.z()); }
      if (C) for (size_t k = 0; k < 3; k++) { f.c(' '); if (obj) f.f(std::round(c.C[i][k] / 255.f * 1e4f) / 1e4f); else f.i(c.C[i][k]); }
      f.c('\n');
      if (N && obj) { Vec3f n = q.dir(c.N[i]); f.s("vn ").f(n.x()).c(' ').f(n.y()).c(' ').f(n.z()).c('\n'); }
    }
    f.close();
  } else if (e == ".stl") throw Error("STL kann keine Punktwolken speichern. Bitte PLY, XYZ oder OBJ wählen.");
  else throw Error("Unbekanntes Dateiformat „" + e + "“. Punktwolken können als PLY, XYZ oder OBJ gespeichert werden.");
}

PointCloud loadPointCloud(const std::string& path) {
  std::string e = extension(path);
  PointCloud c;
  if (e == ".ply") loadPly(path, {}, &c);
  else if (e == ".obj") loadObj(path, {}, &c);
  else if (e == ".xyz" || e == ".txt" || e == ".asc") c = loadXyz(path);
  else throw Error("Unbekanntes Dateiformat „" + e + "“. Punktwolken können aus PLY, XYZ oder OBJ gelesen werden.");
  // ungültige Punkte verwerfen
  size_t n = c.P.size(), k = 0;
  bool N = c.N.size() == n, C = c.C.size() == n, W = c.conf.size() == n;
  for (size_t i = 0; i < n; i++) {
    if (!topo::finite(c.P[i])) continue;
    c.P[k] = c.P[i];
    if (N) c.N[k] = topo::finite(c.N[i]) ? c.N[i] : Vec3f(0, 0, 1);
    if (C) c.C[k] = c.C[i];
    if (W) c.conf[k] = c.conf[i];
    k++;
  }
  c.P.resize(k); c.N.resize(N ? k : 0); c.C.resize(C ? k : 0); c.conf.resize(W ? k : 0);
  if (c.P.empty()) throw Error("Die Datei enthält keine Punkte.");
  return c;
}

}  // namespace scany

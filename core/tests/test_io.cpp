#include "check.h"
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include "geom/mesh_ops.h"
#include "io/mesh_io.h"
using namespace scany;
namespace fs = std::filesystem;
namespace {
// Ausgabeordner über SCANY_IO_DIR wählbar, damit die Dateien extern (trimesh) geprüft werden können
std::string dir() {
  static std::string d = [] {
    const char* e = std::getenv("SCANY_IO_DIR");
    std::string s = e ? e : (fs::temp_directory_path() / ("scany_test_io_" + std::to_string(::getpid()))).string();
    fs::create_directories(s);
    return s + "/";
  }();
  return d;
}
Mesh blob(int nu = 60, int nv = 30) {
  Mesh m;
  m.V.push_back(Vec3f(0, 0, 12.5f));
  for (int j = 1; j < nv; j++) for (int i = 0; i < nu; i++) {
    float t = (float)M_PI * j / nv, p = 2 * (float)M_PI * i / nu, r = 10 + 1.5f * std::sin(3 * p) * std::sin(t);
    m.V.push_back(Vec3f(r * std::sin(t) * std::cos(p), 0.8f * r * std::sin(t) * std::sin(p), 1.25f * r * std::cos(t)));
  }
  m.V.push_back(Vec3f(0, 0, -12.5f));
  auto id = [&](int j, int i) { return 1 + (j - 1) * nu + i % nu; };
  int s = (int)m.V.size() - 1;
  for (int i = 0; i < nu; i++) { m.F.push_back(Vec3i(0, id(1, i), id(1, i + 1))); m.F.push_back(Vec3i(s, id(nv - 1, i + 1), id(nv - 1, i))); }
  for (int j = 1; j < nv - 1; j++) for (int i = 0; i < nu; i++) {
    m.F.push_back(Vec3i(id(j, i), id(j + 1, i), id(j + 1, i + 1)));
    m.F.push_back(Vec3i(id(j, i), id(j + 1, i + 1), id(j, i + 1)));
  }
  return m;
}
void color(Mesh& m) { m.C.clear(); for (auto& v : m.V) m.C.push_back({(uint8_t)(v.x() * 8 + 120), (uint8_t)(v.y() * 8 + 120), (uint8_t)(v.z() * 8 + 120), 255}); }
void texture(Mesh& m) {  // Textur kodiert die Lage: R = x, G = z
  auto t = std::make_shared<ImageU8>(256, 256, 3);
  for (int y = 0; y < 256; y++) for (int x = 0; x < 256; x++) { t->at(x, y, 0) = (uint8_t)x; t->at(x, y, 1) = (uint8_t)(255 - y); t->at(x, y, 2) = 60; }
  m.texture = t;
  m.UV.clear();
  for (auto& f : m.F) for (int i = 0; i < 3; i++) m.UV.push_back(Vec2f((m.V[f[i]].x() + 15) / 30, (m.V[f[i]].z() + 15) / 30));
}
void write(const std::string& p, const std::string& s) { std::ofstream(p, std::ios::binary) << s; }
std::string slurp(const std::string& p) { std::ifstream f(p, std::ios::binary); return {std::istreambuf_iterator<char>(f), {}}; }
bool fails(const std::function<void()>& f) { try { f(); } catch (const Error& e) { return std::strlen(e.what()) > 5; } return false; }
}  // namespace

TEST(jpeg) {
  ImageU8 a(321, 203, 3);
  for (int y = 0; y < a.h; y++) for (int x = 0; x < a.w; x++) { a.at(x, y, 0) = (uint8_t)(x * 255 / a.w); a.at(x, y, 1) = (uint8_t)(y * 255 / a.h); a.at(x, y, 2) = 128; }
  auto j = jpegEncode(a, 90);
  CHECK(j.size() > 500);
  ImageU8 b = jpegDecode(j.data(), j.size(), 3);
  CHECK(b.w == a.w && b.h == a.h && b.ch == 3);
  double e = 0;
  for (size_t i = 0; i < a.px.size(); i++) e += std::abs(a.px[i] - b.px[i]);
  CHECK(e / a.px.size() < 2);
  ImageU8 g = jpegDecode(j.data(), j.size(), 1), h = jpegDecode(j.data(), j.size(), 3, 2);
  CHECK(g.ch == 1 && g.w == 321 && h.w == 161 && h.h == 102);
  CHECK_NEAR(g.at(160, 100), 0.299 * 127 + 0.587 * 125 + 0.114 * 128, 4);
  ImageU8 t = jpegDecode(j.data(), j.size() / 2, 3);  // abgeschnitten: obere Hälfte bleibt brauchbar
  CHECK(t.w == 321 && t.h == 203);
  CHECK_NEAR(t.at(100, 20, 0), b.at(100, 20, 0), 3);
  CHECK(jpegDecode(j.data(), 20, 3).empty());
  std::vector<uint8_t> junk(5000, 0x5A);
  CHECK(jpegDecode(junk.data(), junk.size(), 3).empty() && jpegDecode(nullptr, 0, 3).empty());
  for (size_t i = 30; i < j.size(); i += 17) { auto k = j; k[i] ^= 0xFF; jpegDecode(k.data(), k.size(), 3); }  // darf nicht abstürzen
  auto gray = jpegEncode(g, 80);
  CHECK(jpegDecode(gray.data(), gray.size(), 1).w == 321 && jpegDecode(gray.data(), gray.size(), 3).ch == 3);
}
TEST(roundtrip_all) {
  Mesh m = blob();
  color(m);
  computeNormals(m);
  double v = meshVolume(m);
  CHECK(v > 0);
  for (const char* e : {"stl", "obj", "ply", "3mf"}) for (bool ascii : {false, true}) {
    ExportOptions o;
    o.ascii = ascii;
    std::string p = dir() + (ascii ? "a." : "b.") + e;
    saveMesh(p, m, o);
    Mesh r = loadMesh(p);
    CHECK(r.F.size() == m.F.size() && r.V.size() == m.V.size());
    auto s = meshStats(r);
    CHECK(s.closed && s.components == 1);
    CHECK_NEAR(s.volume, v, 1e-3 * v);
    if (std::string(e) != "stl") {
      CHECK(r.C.size() == r.V.size());
      int worst = 0;
      for (size_t i = 0; i < r.C.size() && i < m.C.size(); i++) for (int k = 0; k < 3; k++) worst = std::max(worst, std::abs(r.C[i][k] - m.C[i][k]));
      CHECK(worst <= 1);
    }
    if (std::string(e) == "ply") CHECK(r.N.size() == r.V.size() && (r.N[5] - m.N[5]).norm() < 1e-5f);
  }
}
TEST(texture_roundtrip) {
  Mesh m = blob();
  texture(m);
  for (const char* e : {"obj", "3mf"}) {
    std::string p = dir() + "tex." + e;
    saveMesh(p, m);
    Mesh r = loadMesh(p);
    CHECK(r.texture && r.texture->w == 256 && r.UV.size() == 3 * r.F.size() && r.F.size() == m.F.size());
    for (size_t i = 0; i < r.UV.size() && i < m.UV.size(); i += 7) CHECK((r.UV[i] - m.UV[i]).norm() < 1e-5f);
  }
  saveMesh(dir() + "tex.ply", m);
  Mesh r = loadMesh(dir() + "tex.ply");
  CHECK(r.C.size() == r.V.size());
  for (size_t i = 0; i < r.V.size(); i += 31) { CHECK_NEAR(r.C[i][0], (r.V[i].x() + 15) / 30 * 256, 2); CHECK_NEAR(r.C[i][1], (r.V[i].z() + 15) / 30 * 256, 2); }
  ExportOptions o;
  o.colors = false;
  saveMesh(dir() + "plain.obj", m, o);
  Mesh q = loadMesh(dir() + "plain.obj");
  CHECK(!q.texture && q.C.empty());
}
TEST(options_scale_zup) {
  Mesh m = blob();
  BBox a = bboxOf(m.V);
  ExportOptions o;
  o.scale = 0.1f;
  o.zUp = true;
  o.name = "Größe <1> & \"2\"";
  for (const char* e : {"stl", "obj", "ply", "3mf"}) {
    saveMesh(dir() + "opt." + e, m, o);
    Mesh r = loadMesh(dir() + "opt." + e);
    BBox b = bboxOf(r.V);
    CHECK_NEAR(b.hi.z(), 0.1 * a.hi.y(), 1e-4);
    CHECK_NEAR(b.lo.y(), -0.1 * a.hi.z(), 1e-4);
    CHECK_NEAR(meshVolume(r), 1e-3 * meshVolume(m), 1e-3);
  }
}
TEST(foreign_files) {
  std::string d = dir();
  write(d + "q.obj", "# Quader\nmtllib fehlt.mtl\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0 0 1\nv 1 0 1\nv 1 1 1\nv 0 1 1\nvn 0 0 1\n"
        "f 4 3 2 1\nf 5//1 6//1 7//1 8//1\nf -8 -7 -3 -4\nf 2 3 7 6\nf 3 4 8 7\nf 4 1 5 8\n");
  Mesh m = loadMesh(d + "q.obj");
  CHECK(m.V.size() == 8 && m.F.size() == 12);
  CHECK_NEAR(meshVolume(m), 1, 1e-6);
  write(d + "mat.mtl", "newmtl rot\nKd 1 0 0\nnewmtl blau\nKd 0 0 1\n");
  write(d + "mat.obj", "mtllib mat.mtl\r\nv 0 0 0\r\nv 1 0 0\r\nv 0 1 0\r\nv 0 0 5\r\nv 1 0 5\r\nv 0 1 5\r\nusemtl rot\r\nf 1 2 3\r\nusemtl blau\r\nf 4 5 6\r\n");
  m = loadMesh(d + "mat.obj");
  CHECK(m.C.size() == 6 && m.C[0][0] == 255 && m.C[0][2] == 0 && m.C[5][2] == 255);
  // STL-ASCII mit Exponenten, Großschreibung, NaN-Dreieck
  write(d + "n.stl", "solid x y\n facet normal 0 0 0\n  outer loop\n   vertex 0 0 0\n   vertex 1e1 0 0\n   vertex 0 +1.0E+01 0\n  endloop\n endfacet\n"
        " facet normal 0 0 0\n  outer loop\n   vertex nan 0 0\n   vertex 1 0 0\n   vertex 0 1 0\n  endloop\n endfacet\nendsolid\n");
  m = loadMesh(d + "n.stl");
  CHECK(m.F.size() == 1 && m.V.size() == 3);
  CHECK_NEAR(meshArea(m), 50, 1e-4);
  // binäres STL, das mit "solid" beginnt und abgeschnitten ist
  Mesh b = blob();
  saveMesh(d + "s.stl", b);
  std::string s = slurp(d + "s.stl");
  std::memcpy(s.data(), "solid abc", 9);
  write(d + "s.stl", s);
  CHECK(loadMesh(d + "s.stl").F.size() == b.F.size());
  write(d + "cut.stl", s.substr(0, 84 + 50 * 100 + 13));
  CHECK(loadMesh(d + "cut.stl").F.size() == 100);
  // PLY: Big Endian, double, unbekannte Eigenschaften und Elemente
  std::string h = "ply\r\nformat binary_big_endian 1.0\r\nelement vertex 4\r\nproperty double x\r\nproperty double y\r\nproperty double z\r\nproperty short foo\r\nproperty list uchar float bar\r\n"
                  "property float red\r\nproperty float green\r\nproperty float blue\r\nelement extra 2\r\nproperty int q\r\nelement face 1\r\nproperty uchar flags\r\nproperty list uchar uint vertex_index\r\nend_header\r\n";
  auto be = [&](const void* q, size_t n) { for (size_t i = 0; i < n; i++) h += ((const char*)q)[n - 1 - i]; };
  double P[4][3] = {{0, 0, 0}, {2, 0, 0}, {2, 2, 0}, {0, 2, 0}};
  for (auto& q : P) {
    for (double x : q) be(&x, 8);
    short k = 7; be(&k, 2);
    h += (char)2; float f = 1.5f; be(&f, 4); be(&f, 4);
    float c[3] = {1, 0.5f, 0}; for (float x : c) be(&x, 4);
  }
  for (int i = 0; i < 2; i++) be(&i, 4);
  h += (char)1; h += (char)4;
  for (uint32_t i = 0; i < 4; i++) be(&i, 4);
  write(d + "be.ply", h);
  m = loadMesh(d + "be.ply");
  CHECK(m.F.size() == 2 && m.C.size() == 4 && m.C[0][0] == 255 && m.C[0][1] == 128);
  CHECK_NEAR(meshArea(m), 4, 1e-6);
  CHECK(!plyIsPointCloud(d + "be.ply"));
}
TEST(errors) {
  std::string d = dir();
  CHECK(fails([&] { loadMesh(d + "gibtesnicht.stl"); }));
  CHECK(fails([&] { loadMesh(d + "x.abc"); }));
  write(d + "leer.stl", "");
  CHECK(fails([&] { loadMesh(d + "leer.stl"); }));
  for (const char* e : {"stl", "obj", "ply", "3mf"}) { write(d + "muell." + e, std::string(300, 'x')); CHECK(fails([&] { loadMesh(d + "muell." + e); })); }
  CHECK(fails([&] { saveMesh(d + "y.stl", Mesh()); }));
  CHECK(fails([&] { saveMesh("/nicht/da/y.3mf", blob()); }));
  // beschädigte Dateien: Fehler oder Teilergebnis, aber kein Absturz
  Mesh m = blob(20, 10);
  color(m);
  for (const char* e : {"3mf", "ply", "obj", "stl"}) {
    saveMesh(d + "c." + e, m);
    std::string s = slurp(d + "c." + e);
    for (size_t i = 0; i < 60; i++) {
      std::string q = s;
      if (i % 3 == 0) q.resize(s.size() * i / 60 + 1);
      else for (size_t k = 0; k < 5; k++) q[(i * 7919 + k * 104729) % q.size()] ^= (char)(1 + i * 37);
      write(d + "d." + e, q);
      try { loadMesh(d + "d." + e); } catch (const Error&) {}
    }
  }
  bool c = false;
  try { saveMesh(d + "abbruch.obj", blob(), {}, [](float f, const char*) { return f < 0.45f; }); } catch (const Cancelled&) { c = true; }
  CHECK(c && !fs::exists(d + "abbruch.obj"));  // keine halbe Datei zurücklassen
}
TEST(point_clouds) {
  std::string d = dir();
  Mesh m = blob();
  color(m);
  PointCloud c = samplePoints(m, 5000);
  c.conf.assign(c.size(), 0.5f);
  for (const char* e : {"ply", "xyz", "obj"}) {
    savePointCloud(d + "pc." + e, c);
    PointCloud r = loadPointCloud(d + "pc." + e);
    CHECK(r.size() == c.size() && r.N.size() == c.size() && r.C.size() == c.size());
    for (size_t i = 0; i < r.size() && i < c.size(); i += 97) {
      CHECK((r.P[i] - c.P[i]).norm() < 1e-5f && (r.N[i] - c.N[i]).norm() < 1e-4f);
      CHECK(std::abs(r.C[i][1] - c.C[i][1]) <= 1);
    }
  }
  CHECK(plyIsPointCloud(d + "pc.ply"));
  CHECK(loadPointCloud(d + "pc.ply").conf.size() == c.size());
  CHECK(fails([&] { savePointCloud(d + "pc.stl", c); }));
  CHECK(fails([&] { loadMesh(d + "pc.ply"); }));
  write(d + "h.xyz", "// Kopf\nX,Y,Z,R,G,B\n1.0,2.0,3.0,255,0,10\n4;5;6;1;2;3\n\n");
  PointCloud h = loadPointCloud(d + "h.xyz");
  CHECK(h.size() == 2 && h.C.size() == 2 && h.C[0][0] == 255 && h.N.empty());
}
TEST(speed) {
  Mesh m = blob(1000, 500);
  color(m);
  for (const char* e : {"stl", "ply", "obj", "3mf"}) {
    auto t0 = std::chrono::steady_clock::now();
    saveMesh(dir() + "big." + e, m);
    auto t1 = std::chrono::steady_clock::now();
    Mesh r = loadMesh(dir() + "big." + e);
    auto t2 = std::chrono::steady_clock::now();
    printf("  %s: %zu Dreiecke, schreiben %.2f s, lesen %.2f s, %.1f MB\n", e, r.F.size(), std::chrono::duration<double>(t1 - t0).count(),
           std::chrono::duration<double>(t2 - t1).count(), fs::file_size(dir() + "big." + e) / 1e6);
    CHECK(r.F.size() == m.F.size());
    fs::remove(dir() + "big." + e);
  }
  if (!std::getenv("SCANY_IO_DIR")) fs::remove_all(dir());  // letzter Test räumt auf
}
TEST_MAIN()

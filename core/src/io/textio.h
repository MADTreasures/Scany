// Schnelles Lesen/Schreiben von Text- und Binärdaten. Nur für src/io.
#pragma once
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>
#include "base/types.h"
#include "io/mesh_io.h"

namespace scany::io {

/// Nur-Lese-Abbild einer Datei (mmap).
class MappedFile {
 public:
  explicit MappedFile(const std::string& path);
  ~MappedFile();
  MappedFile(const MappedFile&) = delete;
  const char* begin() const { return p_; }
  const char* end() const { return p_ + n_; }
  size_t size() const { return n_; }
 private:
  const char* p_ = nullptr;
  size_t n_ = 0;
};

/// Gepufferte Ausgabe; wirft Error bei Schreibfehlern. Ohne close() (Ausnahme/Abbruch) wird die Datei wieder gelöscht.
class Out {
 public:
  explicit Out(const std::string& path);
  ~Out();
  void raw(const void* d, size_t n);
  Out& s(std::string_view t) { raw(t.data(), t.size()); return *this; }
  Out& c(char ch) { raw(&ch, 1); return *this; }
  Out& f(float v);
  Out& i(long long v);
  template <class T> Out& bin(T v) { raw(&v, sizeof v); return *this; }  // Little Endian (alle Zielplattformen)
  void close();
 private:
  void flush();
  std::string path_;
  FILE* f_;
  std::vector<char> b_;
};

inline char* putFloat(char* p, float v) {
  if (!std::isfinite(v)) v = 0;
  return std::to_chars(p, p + 32, v).ptr;  // kürzeste verlustfreie Darstellung, immer mit Punkt
}

/// Zeichenweiser Leser für ASCII-Formate, unabhängig von der Ländereinstellung.
struct Scan {
  const char *p, *e;
  static bool blank(char c) { return c == ' ' || c == '\t' || c == '\r'; }
  void skipBlank() { while (p < e && blank(*p)) p++; }
  void skipSpace() { while (p < e && (blank(*p) || *p == '\n')) p++; }
  void nextLine() { const void* q = p < e ? std::memchr(p, '\n', (size_t)(e - p)) : nullptr; p = q ? (const char*)q + 1 : e; }
  bool eol() { skipBlank(); return p >= e || *p == '\n'; }
  std::string_view word() { skipBlank(); const char* q = p; while (p < e && !blank(*p) && *p != '\n') p++; return {q, (size_t)(p - q)}; }
  std::string_view line() {
    skipBlank();
    const char* q = p;
    while (p < e && *p != '\n') p++;
    const char* t = p;
    while (t > q && blank(t[-1])) t--;
    return {q, (size_t)(t - q)};
  }
  bool num(double& v);   // nächste Zahl (auch nan/inf); false, wenn keine folgt
  bool integer(long long& v);
};

struct Placement {  // Export: Einheit + Achsen
  float s;
  bool z;
  Vec3f pos(const Vec3f& v) const { return s * dir(v); }
  Vec3f dir(const Vec3f& v) const { return z ? Vec3f(v.x(), -v.z(), v.y()) : v; }
};

std::string extension(const std::string& path);   // klein, mit Punkt
std::string directory(const std::string& path);   // mit '/' am Ende oder leer
std::string stem(const std::string& path);
std::shared_ptr<ImageU8> loadTexture(const std::string& path);  // JPEG; nullptr, wenn nicht lesbar
std::string xmlEscape(const std::string& s);

void saveStl(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p);
void saveObj(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p);
void savePly(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p);
void save3mf(const std::string& path, const Mesh& m, const ExportOptions& o, const Progress& p);
Mesh loadStl(const std::string& path, const Progress& p);
Mesh loadObj(const std::string& path, const Progress& p, PointCloud* cloud = nullptr);
Mesh loadPly(const std::string& path, const Progress& p, PointCloud* cloud = nullptr);
Mesh load3mf(const std::string& path, const Progress& p);

/// Materialzuordnung beim Import: je Ecke UV + Textur oder Farbe; wird zu UV/Textur (eine Textur) oder Eckpunktfarben.
struct CornerMaterial {
  std::vector<std::shared_ptr<ImageU8>> tex;   // Texturen
  std::vector<int> faceTex;                    // je Dreieck Index in tex oder -1
  std::vector<Vec2f> uv;                       // je Ecke
  std::vector<Rgba> color;                     // je Ecke (für faceTex < 0)
  std::vector<uint8_t> hasColor;               // je Dreieck
  void apply(Mesh& m) const;
};

}  // namespace scany::io

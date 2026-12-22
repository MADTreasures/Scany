// Kleiner ZIP-Leser/-Schreiber (Deflate über zlib) für 3MF. Nur für src/io.
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace scany::io {

class ZipWriter {
 public:
  explicit ZipWriter(const std::string& path);
  ~ZipWriter();
  void begin(const std::string& name);             // neuer Eintrag (Deflate)
  void write(const void* data, size_t n);
  void write(const std::string& s) { write(s.data(), s.size()); }
  void end();
  void add(const std::string& name, const void* data, size_t n, bool compress = true);
  void finish();                                   // zentrales Verzeichnis schreiben, Datei schließen
 private:
  struct Entry { std::string name; uint32_t crc = 0, csize = 0, usize = 0, offset = 0; uint16_t method = 8; };
  void raw(const void* p, size_t n);
  void header(const Entry& e);
  FILE* f_ = nullptr;
  std::vector<Entry> entries_;
  struct Z; Z* z_ = nullptr;
  uint64_t pos_ = 0;
  uint64_t usize_ = 0, csize_ = 0;
};

class ZipReader {
 public:
  explicit ZipReader(const std::string& path);     // wirft Error, wenn keine ZIP-Datei
  bool has(const std::string& name) const { return find(name) >= 0; }
  std::vector<uint8_t> read(const std::string& name) const;  // Groß-/Kleinschreibung und führender '/' egal
  const std::vector<std::string>& names() const { return names_; }
 private:
  struct Entry { uint32_t method; uint64_t csize, usize, offset; };
  int find(const std::string& name) const;
  std::string path_;
  std::vector<std::string> names_;
  std::vector<Entry> e_;
};

}  // namespace scany::io

#include "io/zip.h"

#include <zlib.h>
#include <algorithm>
#include <cstring>
#include "base/types.h"

namespace scany::io {
namespace {
void p16(std::string& s, uint32_t v) { s += (char)(v & 255); s += (char)(v >> 8 & 255); }
void p32(std::string& s, uint32_t v) { p16(s, v & 0xFFFF); p16(s, v >> 16); }
uint32_t g16(const uint8_t* p) { return p[0] | p[1] << 8; }
uint32_t g32(const uint8_t* p) { return g16(p) | g16(p + 2) << 16; }
uint64_t g64(const uint8_t* p) { return g32(p) | (uint64_t)g32(p + 4) << 32; }
constexpr uint32_t kTime = 0, kDate = (2024 - 1980) << 9 | 1 << 5 | 1;  // fester Zeitstempel: reproduzierbare Dateien
}  // namespace

struct ZipWriter::Z { z_stream s; std::vector<uint8_t> buf; uint32_t crc; };

ZipWriter::ZipWriter(const std::string& path) {
  f_ = std::fopen(path.c_str(), "wb");
  if (!f_) throw Error("Datei kann nicht geschrieben werden: " + path);
}
ZipWriter::~ZipWriter() {
  if (z_) { deflateEnd(&z_->s); delete z_; }
  if (f_) std::fclose(f_);
}
void ZipWriter::raw(const void* p, size_t n) {
  if (n && std::fwrite(p, 1, n, f_) != n) throw Error("Schreibfehler – ist genug Speicherplatz frei?");
  pos_ += n;
}
void ZipWriter::header(const Entry& e) {
  std::string h;
  p32(h, 0x04034b50); p16(h, 20); p16(h, 0); p16(h, e.method); p16(h, kTime); p16(h, kDate);
  p32(h, e.crc); p32(h, e.csize); p32(h, e.usize); p16(h, (uint32_t)e.name.size()); p16(h, 0);
  h += e.name;
  raw(h.data(), h.size());
}
void ZipWriter::begin(const std::string& name) {
  if (z_) end();
  if (pos_ > 0xFFFFFFFFull) throw Error("Die 3MF-Datei wird zu groß (mehr als 4 GB).");
  Entry e;
  e.name = name;
  e.offset = (uint32_t)pos_;
  header(e);
  entries_.push_back(e);
  z_ = new Z;
  std::memset(&z_->s, 0, sizeof z_->s);
  z_->buf.resize(1 << 17);
  z_->crc = 0;
  usize_ = csize_ = 0;
  if (deflateInit2(&z_->s, 5, Z_DEFLATED, -15, 8, Z_DEFAULT_STRATEGY) != Z_OK) { delete z_; z_ = nullptr; throw Error("Zu wenig Speicher zum Komprimieren."); }
}
void ZipWriter::write(const void* data, size_t n) {
  const uint8_t* p = (const uint8_t*)data;
  while (n) {
    uInt k = (uInt)std::min<size_t>(n, 1u << 30);
    z_->crc = (uint32_t)crc32(z_->crc, p, k);
    usize_ += k;
    z_->s.next_in = const_cast<Bytef*>(p);
    z_->s.avail_in = k;
    while (z_->s.avail_in) {
      z_->s.next_out = z_->buf.data();
      z_->s.avail_out = (uInt)z_->buf.size();
      deflate(&z_->s, Z_NO_FLUSH);
      size_t o = z_->buf.size() - z_->s.avail_out;
      raw(z_->buf.data(), o);
      csize_ += o;
    }
    p += k;
    n -= k;
  }
}
void ZipWriter::end() {
  if (!z_) return;
  int r;
  do {
    z_->s.next_out = z_->buf.data();
    z_->s.avail_out = (uInt)z_->buf.size();
    r = deflate(&z_->s, Z_FINISH);
    size_t o = z_->buf.size() - z_->s.avail_out;
    raw(z_->buf.data(), o);
    csize_ += o;
  } while (r == Z_OK || r == Z_BUF_ERROR);
  Entry& e = entries_.back();
  e.crc = z_->crc;
  deflateEnd(&z_->s);
  delete z_;
  z_ = nullptr;
  if (usize_ > 0xFFFFFFFFull || csize_ > 0xFFFFFFFFull) throw Error("Die 3MF-Datei wird zu groß (mehr als 4 GB).");
  e.usize = (uint32_t)usize_;
  e.csize = (uint32_t)csize_;
  // Größen im lokalen Kopf nachtragen (statt Data-Descriptor – besser verträglich mit Slicern)
  std::string h;
  p32(h, e.crc); p32(h, e.csize); p32(h, e.usize);
  if (fseeko(f_, (off_t)e.offset + 14, SEEK_SET) || std::fwrite(h.data(), 1, 12, f_) != 12 || fseeko(f_, 0, SEEK_END))
    throw Error("Schreibfehler – ist genug Speicherplatz frei?");
}
void ZipWriter::add(const std::string& name, const void* data, size_t n, bool compress) {
  if (compress) { begin(name); write(data, n); end(); return; }
  if (z_) end();
  Entry e;
  e.name = name;
  e.method = 0;
  e.offset = (uint32_t)pos_;
  e.csize = e.usize = (uint32_t)n;
  e.crc = (uint32_t)crc32(0, (const Bytef*)data, (uInt)n);
  header(e);
  raw(data, n);
  entries_.push_back(e);
}
void ZipWriter::finish() {
  end();
  std::string d;
  for (auto& e : entries_) {
    p32(d, 0x02014b50); p16(d, 20); p16(d, 20); p16(d, 0); p16(d, e.method); p16(d, kTime); p16(d, kDate);
    p32(d, e.crc); p32(d, e.csize); p32(d, e.usize); p16(d, (uint32_t)e.name.size()); p16(d, 0); p16(d, 0);
    p16(d, 0); p16(d, 0); p32(d, 0); p32(d, e.offset);
    d += e.name;
  }
  uint32_t off = (uint32_t)pos_, len = (uint32_t)d.size();
  p32(d, 0x06054b50); p16(d, 0); p16(d, 0); p16(d, (uint32_t)entries_.size()); p16(d, (uint32_t)entries_.size());
  p32(d, len); p32(d, off); p16(d, 0);
  raw(d.data(), d.size());
  FILE* f = f_;
  f_ = nullptr;
  if (std::fclose(f) != 0) throw Error("Schreibfehler – ist genug Speicherplatz frei?");
}

// ---- Lesen ----------------------------------------------------------------------------------
namespace {
struct File {
  FILE* f;
  explicit File(const std::string& p) : f(std::fopen(p.c_str(), "rb")) { if (!f) throw Error("Datei kann nicht geöffnet werden: " + p); }
  ~File() { std::fclose(f); }
  uint64_t size() { fseeko(f, 0, SEEK_END); return (uint64_t)ftello(f); }
  bool at(uint64_t o, void* d, size_t n) { return fseeko(f, (off_t)o, SEEK_SET) == 0 && std::fread(d, 1, n, f) == n; }
};
std::string norm(const std::string& s) {
  std::string r;
  for (char c : s) r += c == '\\' ? '/' : (char)std::tolower((unsigned char)c);
  while (!r.empty() && r[0] == '/') r.erase(0, 1);
  return r;
}
}  // namespace

ZipReader::ZipReader(const std::string& path) : path_(path) {
  File f(path);
  uint64_t size = f.size();
  const char* bad = "Die Datei ist beschädigt oder keine 3MF-Datei.";
  if (size < 22) throw Error(bad);
  size_t tail = (size_t)std::min<uint64_t>(size, 66000);
  std::vector<uint8_t> t(tail);
  if (!f.at(size - tail, t.data(), tail)) throw Error(bad);
  ptrdiff_t e = (ptrdiff_t)tail - 22;
  while (e >= 0 && g32(&t[(size_t)e]) != 0x06054b50) e--;
  if (e < 0) throw Error(bad);
  uint64_t count = g16(&t[(size_t)e + 10]), len = g32(&t[(size_t)e + 12]), off = g32(&t[(size_t)e + 16]);
  if (e >= 20 && g32(&t[(size_t)e - 20]) == 0x07064b50) {  // ZIP64
    uint8_t h[56];
    if (f.at(g64(&t[(size_t)e - 12]), h, 56) && g32(h) == 0x06064b50) { count = g64(h + 32); len = g64(h + 40); off = g64(h + 48); }
  }
  if (off + len > size || len > (1u << 28)) throw Error(bad);
  std::vector<uint8_t> d((size_t)len);
  if (!f.at(off, d.data(), d.size())) throw Error(bad);
  size_t p = 0;
  for (uint64_t i = 0; i < count && p + 46 <= d.size() && g32(&d[p]) == 0x02014b50; i++) {
    size_t nl = g16(&d[p + 28]), xl = g16(&d[p + 30]), cl = g16(&d[p + 32]);
    if (p + 46 + nl + xl + cl > d.size()) break;
    Entry en{g16(&d[p + 10]), g32(&d[p + 20]), g32(&d[p + 24]), g32(&d[p + 42])};
    for (size_t x = p + 46 + nl; x + 4 <= p + 46 + nl + xl;) {  // ZIP64-Zusatzfeld
      size_t id = g16(&d[x]), l = g16(&d[x + 2]), q = x + 4;
      if (q + l > d.size()) break;
      if (id == 1) {
        size_t end = q + l;
        if (en.usize == 0xFFFFFFFF && q + 8 <= end) { en.usize = g64(&d[q]); q += 8; }
        if (en.csize == 0xFFFFFFFF && q + 8 <= end) { en.csize = g64(&d[q]); q += 8; }
        if (en.offset == 0xFFFFFFFF && q + 8 <= end) en.offset = g64(&d[q]);
      }
      x += 4 + l;
    }
    names_.push_back(norm(std::string((char*)&d[p + 46], nl)));
    e_.push_back(en);
    p += 46 + nl + xl + cl;
  }
}

int ZipReader::find(const std::string& name) const {
  auto it = std::find(names_.begin(), names_.end(), norm(name));
  return it == names_.end() ? -1 : (int)(it - names_.begin());
}

std::vector<uint8_t> ZipReader::read(const std::string& name) const {
  int i = find(name);
  if (i < 0) throw Error("Die 3MF-Datei ist unvollständig (" + name + " fehlt).");
  const Entry& e = e_[(size_t)i];
  File f(path_);
  uint8_t h[30];
  uint64_t size = f.size();
  if (!f.at(e.offset, h, 30) || g32(h) != 0x04034b50) throw Error("Die 3MF-Datei ist beschädigt.");
  uint64_t off = e.offset + 30 + g16(h + 26) + g16(h + 28);
  if (off + e.csize > size || e.usize > (uint64_t)3 << 30) throw Error("Die 3MF-Datei ist beschädigt oder zu groß.");
  std::vector<uint8_t> c((size_t)e.csize);
  if (!c.empty() && !f.at(off, c.data(), c.size())) throw Error("Die 3MF-Datei ist beschädigt.");
  if (e.method == 0) return c;
  if (e.method != 8) throw Error("Die 3MF-Datei benutzt eine nicht unterstützte Komprimierung.");
  if (e.usize > e.csize * 1100 + 1000) throw Error("Die 3MF-Datei ist beschädigt.");  // Deflate schafft höchstens ~1:1032
  std::vector<uint8_t> r((size_t)e.usize);
  z_stream s;
  std::memset(&s, 0, sizeof s);
  if (inflateInit2(&s, -15) != Z_OK) throw Error("Zu wenig Speicher.");
  size_t in = 0, out = 0;
  int rc = Z_OK;
  while (rc == Z_OK && out < r.size()) {
    if (!s.avail_in) { uInt k = (uInt)std::min<size_t>(c.size() - in, 1u << 30); s.next_in = c.data() + in; s.avail_in = k; in += k; }
    uInt k = (uInt)std::min<size_t>(r.size() - out, 1u << 30);
    s.next_out = r.data() + out;
    s.avail_out = k;
    rc = inflate(&s, Z_NO_FLUSH);
    out += k - s.avail_out;
  }
  inflateEnd(&s);
  if (out != r.size()) throw Error("Die 3MF-Datei ist beschädigt.");
  return r;
}

}  // namespace scany::io

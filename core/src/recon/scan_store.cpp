#include "recon/scan_store.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

#include "base/log.h"
#include "base/parallel.h"

namespace scany {
namespace {
constexpr uint32_t kMagic = 0x31465353;   // "SSF1"
struct Head { uint32_t magic, bytes; double t; float pose[12]; float fitness, sharp, centerZ; uint32_t nMarkers, depthBytes, jpegBytes; };
std::string errText() { return errno == ENOSPC ? "Der Speicher des Handys ist voll" : std::string("Speichern fehlgeschlagen: ") + strerror(errno); }
}  // namespace

// Zeilenstreifen unabhängig gepackt: Vorhersage = Medianprädiktor (links, oben, links+oben-linksoben), Zickzack, Blöcke zu 16 mit fester Bitbreite.
static inline int predict(const uint16_t* r, const uint16_t* up, int x) {
  int a = x ? r[x - 1] : (up ? up[0] : 0);
  if (!up || !x) return a;
  int b = up[x], c = up[x - 1];
  if (!a) return b;
  if (!b || !c) return a;
  int mx = std::max(a, b), mn = std::min(a, b);
  return c >= mx ? mn : c <= mn ? mx : a + b - c;
}
static const uint8_t kWidth[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 16};

std::vector<uint8_t> packDepth(const ImageU16& d) {
  const int S = 8, w = d.w, h = d.h;
  std::vector<uint8_t> part[8];
  parallelFor(S, 1, [&](size_t s) {
    auto& o = part[s];
    o.reserve((size_t)w * h / S);
    uint64_t acc = 0; int nb = 0;
    auto put = [&](uint32_t v, int n) { acc |= (uint64_t)v << nb; nb += n; while (nb >= 8) { o.push_back((uint8_t)acc); acc >>= 8; nb -= 8; } };
    uint16_t z[16];
    for (int y = h * (int)s / S; y < h * ((int)s + 1) / S; y++) {
      const uint16_t *r = d.row(y), *up = y > h * (int)s / S ? d.row(y - 1) : nullptr;
      for (int x = 0; x < w; x += 16) {
        int n = std::min(16, w - x);
        uint16_t any = 0;
        for (int i = 0; i < n; i++) { int16_t e = (int16_t)(r[x + i] - predict(r, up, x + i)); z[i] = (uint16_t)((uint16_t)e << 1 ^ (e >> 15)); any |= z[i]; }
        int bits = any ? 32 - __builtin_clz(any) : 0, c = bits > 14 ? 15 : bits;
        put(c, 4);
        for (int i = 0; i < n && c; i++) put(z[i], kWidth[c]);
      }
    }
    if (nb) o.push_back((uint8_t)acc);
  });
  std::vector<uint8_t> out(8 + 4 * S);
  uint32_t hd[2] = {(uint32_t)w, (uint32_t)h};
  memcpy(out.data(), hd, 8);
  for (int s = 0; s < S; s++) { uint32_t n = (uint32_t)part[s].size(); memcpy(&out[8 + 4 * s], &n, 4); }
  for (auto& p : part) out.insert(out.end(), p.begin(), p.end());
  return out;
}
bool unpackDepth(const uint8_t* p, size_t n, ImageU16& out) {
  const int S = 8;
  if (n < 8 + 4 * S) return false;
  uint32_t hd[2], len[S];
  memcpy(hd, p, 8); memcpy(len, p + 8, 4 * S);
  if (hd[0] < 1 || hd[1] < 8 || hd[0] > 8192 || hd[1] > 8192) return false;
  size_t off[S + 1] = {8 + 4 * S};
  for (int s = 0; s < S; s++) off[s + 1] = off[s] + len[s];
  if (off[S] > n) return false;
  const int w = hd[0], h = hd[1];
  if (out.w != w || out.h != h) out = ImageU16(w, h);
  parallelFor(S, 1, [&](size_t s) {
    const uint8_t *q = p + off[s], *e = p + off[s + 1];
    uint64_t acc = 0; int nb = 0;
    auto get = [&](int k) { while (nb < k) { acc |= (uint64_t)(q < e ? *q++ : 0) << nb; nb += 8; } uint32_t v = (uint32_t)(acc & ((1ull << k) - 1)); acc >>= k; nb -= k; return v; };
    for (int y = h * (int)s / S; y < h * ((int)s + 1) / S; y++) {
      uint16_t* r = out.row(y);
      const uint16_t* up = y > h * (int)s / S ? out.row(y - 1) : nullptr;
      for (int x = 0; x < w; x += 16) {
        int c = get(4), m = std::min(16, w - x);
        for (int i = 0; i < m; i++) { uint32_t z = c ? get(kWidth[c]) : 0; int16_t d = (int16_t)(z >> 1 ^ -(z & 1)); r[x + i] = (uint16_t)(predict(r, up, x + i) + d); }
      }
    }
  });
  return true;
}

ScanWriter::ScanWriter(const std::string& dir) : dir_(dir) {
  mkdir(dir.c_str(), 0775);
  f_ = fopen((dir + "/frames.bin").c_str(), "wb");
  if (!f_) throw Error("Scan-Ordner kann nicht beschrieben werden (" + std::string(strerror(errno)) + ")");
  setvbuf(f_, nullptr, _IOFBF, 1 << 20);
}
ScanWriter::~ScanWriter() { if (f_) fclose(f_); }
void ScanWriter::flush() { if (f_) fflush(f_); }
void ScanWriter::write(Keyframe& k, const std::vector<uint8_t>& d, const std::vector<uint8_t>& jpeg) {
  Head h{};
  h.magic = kMagic; h.t = k.t;
  for (int i = 0; i < 12; i++) h.pose[i] = k.pose.matrix()(i / 4, i % 4);
  h.fitness = k.fitness; h.sharp = k.sharp; h.centerZ = k.centerZ;
  h.nMarkers = (uint32_t)k.markers.size(); h.depthBytes = (uint32_t)d.size(); h.jpegBytes = (uint32_t)jpeg.size();
  h.bytes = (uint32_t)(sizeof h + h.nMarkers * 12 + h.depthBytes + h.jpegBytes);
  k.offset = size_; k.bytes = h.bytes;
  bool ok = fwrite(&h, sizeof h, 1, f_) == 1;
  for (auto& m : k.markers) ok = ok && fwrite(m.data(), 12, 1, f_) == 1;
  ok = ok && fwrite(d.data(), 1, d.size(), f_) == d.size() && (jpeg.empty() || fwrite(jpeg.data(), 1, jpeg.size(), f_) == jpeg.size());
  if (!ok) { std::string e = errText(); clearerr(f_); truncate(k.offset); throw Error(e); }
  size_ += h.bytes;
}
void ScanWriter::truncate(uint64_t n) {
  fflush(f_);
  if (ftruncate(fileno(f_), (off_t)n) == 0) { fseeko(f_, (off_t)n, SEEK_SET); size_ = n; }
}

ScanReader::ScanReader(const std::string& file, int) {
  fd_ = open(file.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd_ < 0) throw Error("Scandaten fehlen (frames.bin)");
}
ScanReader::~ScanReader() { if (fd_ >= 0) close(fd_); }
bool ScanReader::read(const Keyframe& k, FrameData& o, bool depth, bool color) const {
  if (k.bytes < sizeof(Head) || k.bytes > (64u << 20)) return false;
  std::vector<uint8_t> b(k.bytes);
  size_t got = 0;
  while (got < b.size()) { ssize_t r = pread(fd_, b.data() + got, b.size() - got, (off_t)(k.offset + got)); if (r <= 0) return false; got += (size_t)r; }
  Head h;
  memcpy(&h, b.data(), sizeof h);
  size_t a = sizeof h + (size_t)h.nMarkers * 12;
  if (h.magic != kMagic || h.bytes != k.bytes || a + h.depthBytes + h.jpegBytes != h.bytes) return false;
  if (depth && !unpackDepth(b.data() + a, h.depthBytes, o.raw)) return false;
  o.jpeg.clear();
  if (color) o.jpeg.assign(b.begin() + a + h.depthBytes, b.end());
  return true;
}
Json poseJson(const Pose& p) { Json j = Json::array(); for (int i = 0; i < 16; i++) j.push(p.matrix()(i / 4, i % 4)); return j; }
Pose poseFromJson(const Json& j) {
  Pose p = Pose::Identity();
  if (j.size() >= 12) {
    for (int i = 0; i < 12; i++) p.matrix()(i / 4, i % 4) = j[i].f();
    p.linear() = Eigen::Quaternionf(p.linear()).normalized().toRotationMatrix();
  }
  return p;
}

ScanReader::ScanReader(const std::string& dir) : ScanReader(dir + "/frames.bin", 0) {
  FILE* f = fopen((dir + "/scan.json").c_str(), "rb");
  if (!f) throw Error("Scan ist unvollständig (scan.json fehlt)");
  std::string s; char buf[65536]; size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0) s.append(buf, n);
  fclose(f);
  meta = Json::parse(s);
  rig = RigModel::fromJson(meta["rig"].dump());
  law = {meta["law"]["a"].f(), meta["law"]["b"].f()};
  if (rig.w < 16 || !(rig.fx > 0) || !(law.a > 0)) throw Error("Scandaten sind beschädigt (Kalibrierung)");
  struct stat st{};
  fstat(fd_, &st);
  uint64_t end = 0;
  for (auto& j : meta["frames"].items()) {
    Keyframe k;
    k.t = j["t"].d(); k.pose = poseFromJson(j["pose"]); k.fitness = j["fit"].f(); k.sharp = j["sharp"].f(1); k.centerZ = j["z"].f();
    k.offset = (uint64_t)j["off"].l(); k.bytes = (uint32_t)j["len"].l();
    for (auto& m : j["markers"].items()) k.markers.push_back({m[0].f(), m[1].f(), m[2].f()});
    if (k.offset + k.bytes > (uint64_t)st.st_size) break;
    end = k.offset + k.bytes;
    frames.push_back(k);
  }
  // Bilder, die nach dem letzten Speichern von scan.json geschrieben wurden (App beendet, Akku leer)
  if (!meta["complete"].b(true)) {
    Head h;
    size_t before = frames.size();
    while (pread(fd_, &h, sizeof h, (off_t)end) == (ssize_t)sizeof h && h.magic == kMagic && h.bytes >= sizeof h && end + h.bytes <= (uint64_t)st.st_size && h.nMarkers < 1000) {
      Keyframe k;
      k.t = h.t; k.offset = end; k.bytes = h.bytes; k.fitness = h.fitness; k.sharp = h.sharp; k.centerZ = h.centerZ;
      for (int i = 0; i < 12; i++) k.pose.matrix()(i / 4, i % 4) = h.pose[i];
      k.markers.resize(h.nMarkers);
      if (h.nMarkers && pread(fd_, k.markers.data(), h.nMarkers * 12, (off_t)(end + sizeof h)) < 0) break;
      frames.push_back(k);
      end += h.bytes;
    }
    if (frames.size() > before) LOGI("scan", "%zu Schlüsselbilder aus unvollständigem Scan wiederhergestellt", frames.size() - before);
  }
}

void writeScanJson(const std::string& dir, Json meta, const RigModel& rig, const DepthLaw& law, const std::vector<Keyframe>& frames) {
  meta["rig"] = Json::parse(rig.toJson());
  Json l = Json::object(); l["a"] = (double)law.a; l["b"] = (double)law.b; meta["law"] = l;
  Json a = Json::array();
  for (auto& k : frames) {
    Json j = Json::object();
    j["t"] = k.t; j["pose"] = poseJson(k.pose); j["fit"] = k.fitness; j["sharp"] = k.sharp; j["z"] = k.centerZ; j["off"] = (int64_t)k.offset; j["len"] = (int64_t)k.bytes;
    if (!k.markers.empty()) { Json m = Json::array(); for (auto& p : k.markers) m.push(Json::vec(p, 3)); j["markers"] = m; }
    a.push(j);
  }
  meta["frames"] = a;
  std::string s = meta.dump(), path = dir + "/scan.json", tmp = path + ".tmp";
  FILE* f = fopen(tmp.c_str(), "wb");
  if (!f) throw Error(errText());
  bool ok = fwrite(s.data(), 1, s.size(), f) == s.size();
  ok = fflush(f) == 0 && ok; fsync(fileno(f)); fclose(f);
  if (!ok || rename(tmp.c_str(), path.c_str()) != 0) throw Error(errText());
}
}  // namespace scany

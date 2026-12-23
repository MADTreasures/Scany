#include "usb/orbbec.h"

#include <unistd.h>

#include <cerrno>
#include <cstring>

#include "base/log.h"

namespace scany::usb {
namespace {
constexpr uint16_t kReq = 0x4D47, kResp = 0x4252;
uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | p[1] << 8); }
uint32_t u32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
float f32(const uint8_t* p) { float f; memcpy(&f, p, 4); return f; }
void p16(std::vector<uint8_t>& v, uint16_t x) { v.push_back(x & 255); v.push_back(x >> 8); }
void p32(std::vector<uint8_t>& v, uint32_t x) { for (int i = 0; i < 4; i++) v.push_back((uint8_t)(x >> (8 * i))); }
std::string str(const uint8_t* p, size_t n) { size_t k = 0; while (k < n && p[k]) k++; return std::string((const char*)p, k); }
int selFor(size_t bytes) { return bytes <= 64 ? 2 : bytes <= 512 ? 1 : 3; }
int sizeOf(int sel) { return sel == 2 ? 64 : sel == 1 ? 512 : 1024; }
/// Nur diese Befehle werden je gesendet. Firmware-/Dateibefehle und bekannte Absturzauslöser sind ausgeschlossen.
bool allowed(uint16_t op, const std::vector<uint8_t>& pl) {
  uint32_t id = pl.size() >= 4 ? u32(pl.data()) : 0;
  switch (op) {
    case 1: case 26: case 29: case 31: return true;
    case 17: case 18: case 19: return id >= 4000 && id < 4200;   // Rohdatenlisten lesen (Init/Lesen/Ende)
    case 25: return true;                                         // Kalibrierspeicher lesen (kein Schreibbefehl)
    case 2: return true;
    case 3: case 27: return id != 1044;      // 1044 hängt die Firmware auf
    case 28: return id == StructDepthMode;
    case 30: return true;
    default: return false;
  }
}
}  // namespace

int OrbbecXu::xuSet(int sel, const uint8_t* d, int n) {
  return t_.control(0x21, 0x01, (uint16_t)(sel << 8), (uint16_t)(unit_ << 8 | iface_), (void*)d, n, 1000);
}
int OrbbecXu::xuGet(int sel, uint8_t* d, int n) {
  return t_.control(0xA1, 0x81, (uint16_t)(sel << 8), (uint16_t)(unit_ << 8 | iface_), d, n, 1000);
}

int OrbbecXu::request(uint16_t op, const std::vector<uint8_t>& pl, std::vector<uint8_t>* reply, int timeoutMs) {
  if (!allowed(op, pl)) return 2;
  std::lock_guard<std::mutex> l(mu_);
  const int attempts = (op == 31 || op == 19) ? 1 : (op == 17 || op == 18 || op == 25) ? 2 : 4;
  int silent = 0;
  for (int attempt = 0; attempt < attempts; attempt++) {
    std::vector<uint8_t> m;
    uint16_t id = ++reqId_;
    size_t half = (pl.size() + 1) / 2;
    p16(m, kReq); p16(m, (uint16_t)half); p16(m, op); p16(m, id);
    m.insert(m.end(), pl.begin(), pl.end());
    int sel = selFor(m.size());
    m.resize(sizeOf(sel));
    int r = xuSet(sel, m.data(), (int)m.size());
    if (r < 0) { errors_++; if (r == -ENODEV) return r; usleep(3000); if (attempt + 1 == attempts) return r; continue; }
    // Antwortgröße richtet sich nach dem Befehl
    int rsel = (op == 3 || op == 5 || op == 27) ? 1 : (op == 30 || op == 18 || op == 25) ? 3 : 2;
    if (silent == 1) rsel = rsel == 2 ? 1 : 2;   // manche Firmware antwortet auf dem kleineren/größeren Kanal
    if (silent == 2) rsel = 3;
    uint8_t b[1024];
    int polls = std::max(1, timeoutMs), status = -ETIMEDOUT;
    for (int k = 0; k < polls; k++) {
      r = xuGet(rsel, b, sizeOf(rsel));
      if (r == -ENODEV) return r;
      if (r >= 10 && u16(b) == kResp && u16(b + 6) == id) {
        status = u16(b + 8);
        if (reply) {
          int data = u16(b + 2) * 2 - 2;  // Größe in Halbwörtern inkl. Statuswort
          data = std::max(0, std::min(data, r - 10));
          reply->assign(b + 10, b + 10 + data);
        }
        break;
      }
      usleep(1000);
    }
    if (status == 3) { usleep(20000); continue; }          // beschäftigt
    if (status == -ETIMEDOUT) { errors_++; silent++; LOGW("xu", "Befehl %d ohne Antwort", op); continue; }
    return status;
  }
  return -ETIMEDOUT;
}

std::optional<PropValue> OrbbecXu::getProp(uint32_t id) {
  std::vector<uint8_t> p, r;
  p32(p, id);
  if (request(1, p, &r) != 0 || r.size() < 4) return {};
  PropValue v;
  v.cur = (int)u32(&r[0]);
  if (r.size() >= 20) { v.max = (int)u32(&r[4]); v.min = (int)u32(&r[8]); v.def = (int)u32(&r[12]); v.step = std::max(1, (int)u32(&r[16])); }
  return v;
}
int OrbbecXu::setProp(uint32_t id, int32_t val) {
  std::vector<uint8_t> p;
  p32(p, id); p32(p, (uint32_t)val);
  int s = request(2, p, nullptr);
  if (s) LOGI("xu", "Eigenschaft %u = %d: Status %d", id, val, s);
  return s;
}
std::optional<std::vector<uint8_t>> OrbbecXu::getStruct(uint32_t id) {
  std::vector<uint8_t> p, r;
  p32(p, id);
  int s = request(3, p, &r);
  if (s) { LOGI("xu", "Struktur %u: Status %d", id, s); return {}; }
  return r;
}
std::optional<std::vector<uint8_t>> OrbbecXu::getStructV11(uint32_t id, uint16_t* ver) {
  std::vector<uint8_t> p, r;
  p32(p, id);
  int s = request(27, p, &r);
  if (s || r.size() < 2) { LOGI("xu", "Struktur %u (v1.1): Status %d", id, s); return {}; }
  if (ver) *ver = u16(&r[0]);
  r.erase(r.begin(), r.begin() + 2);
  return r;
}
std::optional<std::vector<uint8_t>> OrbbecXu::readList(uint32_t id, uint16_t* cmdVer) {
  std::vector<uint8_t> p, r;
  p32(p, id);
  int s = request(29, p, &r);
  if (s || r.size() < 6) { LOGI("xu", "Liste %u: Status %d", id, s); return {}; }
  if (cmdVer) *cmdVer = u16(&r[0]);
  uint32_t size = u32(&r[2]);
  std::vector<uint8_t> out;
  if (size > (1u << 20)) { LOGW("xu", "Liste %u: unglaubwürdige Größe %u", id, size); size = 0; }
  bool ok = true;
  while (out.size() < size) {
    uint32_t len = std::min<uint32_t>(size - (uint32_t)out.size(), 960);
    std::vector<uint8_t> q, d;
    p32(q, id); p32(q, (uint32_t)out.size()); p32(q, len);
    s = request(30, q, &d);
    if (s || d.empty()) { LOGW("xu", "Liste %u bei %zu/%u abgebrochen: Status %d", id, out.size(), size, s); ok = false; break; }
    d.resize(std::min<size_t>(d.size(), len));
    out.insert(out.end(), d.begin(), d.end());
  }
  request(31, p, nullptr);
  if (!ok || out.empty()) return {};
  return out;
}

std::optional<std::vector<uint8_t>> OrbbecXu::readRaw(uint32_t id, int* status) {
  std::vector<uint8_t> p, r;
  p32(p, id);
  int s = request(17, p, &r, 250);
  if (status) *status = s;
  if (s || r.size() < 4) return {};
  uint32_t size = u32(&r[0]);
  if (size == 0 || size > (1u << 18)) { if (status) *status = 1; request(19, p, nullptr, 250); return {}; }
  std::vector<uint8_t> out;
  while (out.size() < size) {
    uint32_t len = std::min<uint32_t>(size - (uint32_t)out.size(), 768);
    std::vector<uint8_t> q, d;
    p32(q, id); p32(q, (uint32_t)out.size()); p32(q, len);
    s = request(18, q, &d, 250);
    if (s || d.empty()) { if (status) *status = s ? s : 1; out.clear(); break; }
    d.resize(std::min<size_t>(d.size(), len));
    out.insert(out.end(), d.begin(), d.end());
  }
  request(19, p, nullptr, 250);
  if (out.empty()) return {};
  return out;
}
std::optional<std::vector<uint8_t>> OrbbecXu::readFlash(uint32_t addr, uint32_t bytes, int* status) {
  std::vector<uint8_t> out;
  while (out.size() < bytes) {
    uint32_t len = std::min<uint32_t>(bytes - (uint32_t)out.size(), 768);
    std::vector<uint8_t> q, d;
    p32(q, addr + (uint32_t)out.size()); p16(q, (uint16_t)((len + 1) / 2));
    int s = request(25, q, &d, 250);
    if (status) *status = s;
    if (s || d.empty()) return {};
    d.resize(std::min<size_t>(d.size(), len));
    out.insert(out.end(), d.begin(), d.end());
    if (d.size() < len) break;
  }
  if (out.empty()) return {};
  return out;
}

DeviceVersion parseVersion(const std::vector<uint8_t>& d) {
  DeviceVersion v;
  auto s = [&](size_t o, size_t n) { return d.size() >= o + n ? str(&d[o], n) : std::string(); };
  v.firmware = s(0, 16); v.hardware = s(16, 16); v.sdk = s(32, 16); v.depthChip = s(48, 16); v.systemChip = s(64, 16); v.serial = s(80, 16);
  if (d.size() > 100) v.name = str(&d[100], std::min<size_t>(d.size() - 100, 32));
  return v;
}
std::vector<DepthMode> parseModeList(const std::vector<uint8_t>& d) {
  std::vector<DepthMode> out;
  for (size_t o = 0; o + 52 <= d.size(); o += 52) {
    DepthMode m;
    memcpy(m.checksum.data(), &d[o], 16);
    m.name = str(&d[o + 16], 32);
    m.option = u32(&d[o + 48]);
    m.raw.assign(d.begin() + o, d.begin() + o + 52);
    if (!m.name.empty()) out.push_back(std::move(m));
  }
  return out;
}
std::vector<DepthCalib> parseDepthCalib(const std::vector<uint8_t>& d) {
  std::vector<DepthCalib> out;
  for (size_t o = 0; o + 28 <= d.size(); o += 28)
    out.push_back({u32(&d[o]), f32(&d[o + 4]), f32(&d[o + 8]), f32(&d[o + 12]), f32(&d[o + 16]), f32(&d[o + 20]), (int)u32(&d[o + 24])});
  return out;
}
std::vector<CameraParam> parseCameraParams(const std::vector<uint8_t>& d) {
  std::vector<CameraParam> out;
  for (size_t o = 0; o + 152 <= d.size(); o += 152) {
    CameraParam c;
    auto in = [&](size_t q) { return Intrinsics{f32(&d[q]), f32(&d[q + 4]), f32(&d[q + 8]), f32(&d[q + 12]), (int16_t)u16(&d[q + 16]), (int16_t)u16(&d[q + 18])}; };
    c.depth = in(o);
    c.color = in(o + 20);
    for (int i = 0; i < 8; i++) { c.dDist[i] = f32(&d[o + 40 + 4 * i]); c.cDist[i] = f32(&d[o + 72 + 4 * i]); }
    for (int i = 0; i < 9; i++) c.R[i] = f32(&d[o + 104 + 4 * i]);
    for (int i = 0; i < 3; i++) c.T[i] = f32(&d[o + 140 + 4 * i]);
    out.push_back(c);
  }
  return out;
}
std::vector<D2CProfile> parseD2C(const std::vector<uint8_t>& d) {
  std::vector<D2CProfile> out;
  for (size_t o = 0; o + 22 <= d.size(); o += 22) {
    D2CProfile p{u16(&d[o]), u16(&d[o + 2]), u16(&d[o + 4]), u16(&d[o + 6]), d[o + 8], d[o + 9], f32(&d[o + 10]), {}};
    for (int i = 0; i < 4; i++) p.crop[i] = (int16_t)u16(&d[o + 14 + 2 * i]);
    out.push_back(p);
  }
  return out;
}

std::optional<DeviceVersion> OrbbecXu::version() {
  auto r = getStruct(StructVersion);
  if (!r) return {};
  return parseVersion(*r);
}
std::vector<DepthMode> OrbbecXu::depthModes() { auto r = readList(ListModes); return r ? parseModeList(*r) : std::vector<DepthMode>{}; }
std::string OrbbecXu::currentDepthMode() {
  auto r = getStructV11(StructDepthMode);
  if (!r || r->size() < 48) r = getStruct(StructDepthMode);
  return r && r->size() >= 48 ? str(&(*r)[16], 32) : std::string();
}
int OrbbecXu::setDepthMode(const DepthMode& m) {
  std::vector<uint8_t> p;
  p32(p, StructDepthMode);
  p16(p, 0);
  p.insert(p.end(), m.raw.begin(), m.raw.end());
  return request(28, p, nullptr, 1500);
}
std::vector<DepthCalib> OrbbecXu::depthCalib() { auto r = readList(ListDepthCalib); return r ? parseDepthCalib(*r) : std::vector<DepthCalib>{}; }
std::vector<CameraParam> OrbbecXu::cameraParams() { auto r = readList(ListCameraParams); return r ? parseCameraParams(*r) : std::vector<CameraParam>{}; }
std::vector<D2CProfile> OrbbecXu::d2cProfiles() { auto r = readList(ListD2C); return r ? parseD2C(*r) : std::vector<D2CProfile>{}; }
}  // namespace scany::usb

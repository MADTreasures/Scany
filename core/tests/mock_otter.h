// Emulierter Scanner auf USB-Transportebene (nur für Tests): echte Deskriptorstruktur, Herstellerprotokoll, UVC-Pakete, HID.
#pragma once
#include <condition_variable>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

#include "otter_fixture.h"
#include "usb/otter.h"
namespace mock {
using namespace scany;
using namespace scany::usb;
using Bytes = std::vector<uint8_t>;
inline void p16(Bytes& v, int x) { v.push_back(x & 255); v.push_back(x >> 8 & 255); }
inline void p32(Bytes& v, uint32_t x) { p16(v, x & 0xffff); p16(v, x >> 16); }
inline void pf(Bytes& v, float f) { uint32_t u; memcpy(&u, &f, 4); p32(v, u); }
inline uint32_t g32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

inline Bytes otterDescriptors() {
  Bytes d{18, 1, 0x20, 3, 0xEF, 2, 1, 9};
  p16(d, 0x2BC5); p16(d, 0x06DA); p16(d, 0x0100);
  d.insert(d.end(), {1, 2, 3, 1});
  Bytes c;
  auto add = [&](std::initializer_list<int> l) { for (int v : l) c.push_back((uint8_t)v); };
  auto vcs = [&](int vc, int vs, bool xu) {
    add({9, 4, vc, 0, 0, 14, 1, 1, 0});
    add({13, 0x24, 1, 0x10, 1, 0, 0, 0, 0, 0, 0, 1, vs});
    add({18, 0x24, 2, 1, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0x0A, 0, 0});
    add({11, 0x24, 5, 3, 1, 0, 0, 2, 0x7f, 0x17, 0});
    if (xu) {
      add({28, 0x24, 6, 4, 0xa1, 0x51, 0x57, 0xa5, 0xc5, 0xf3, 0x5e, 0x4a, 0x8d, 0x5a, 0x68, 0x54, 0xb8, 0xfa, 0x27, 0x16, 3, 1, 3, 2, 7, 0, 0, 0});
    }
  };
  auto frame = [&](int sub, int idx, int w, int h) {
    Bytes f{0, 0x24, (uint8_t)sub, (uint8_t)idx, 0};
    p16(f, w); p16(f, h); p32(f, 1000); p32(f, 2000); p32(f, w * h * 2); p32(f, 666666); f.push_back(5);
    for (int fps : {5, 10, 15, 20, 30}) p32(f, 10000000 / fps);
    f[0] = (uint8_t)f.size();
    c.insert(c.end(), f.begin(), f.end());
  };
  auto unc = [&](int idx, const char* cc, int n) {
    Bytes f{27, 0x24, 4, (uint8_t)idx, (uint8_t)n, (uint8_t)cc[0], (uint8_t)cc[1], (uint8_t)cc[2], (uint8_t)cc[3], 0, 0, 0x10, 0, 0x80, 0, 0, 0xaa, 0, 0x38, 0x9b, 0x71, 16, 1, 0, 0, 0, 0};
    c.insert(c.end(), f.begin(), f.end());
  };
  auto ep = [&](int a) { add({7, 5, a, 2, 0, 4, 0}); add({6, 0x30, 15, 0, 0, 0}); };
  auto vsHead = [&](int vs, int e) { add({9, 4, vs, 0, 1, 14, 2, 1, 0}); add({14, 0x24, 1, 1, 0, 0, e, 0, 1, 0, 0, 0, 1, 0}); };
  vcs(0, 1, true); vsHead(1, 0x81);
  unc(1, "Y14 ", 4); frame(5, 1, 320, 200); frame(5, 2, 640, 400); frame(5, 3, 1280, 800); frame(5, 4, 800, 600);
  unc(2, "Y10 ", 3); frame(5, 1, 320, 200); frame(5, 2, 640, 400); frame(5, 3, 1280, 800);
  unc(3, "Y800", 4); frame(5, 1, 320, 200); frame(5, 2, 640, 400); frame(5, 3, 1280, 800); frame(5, 4, 800, 600);
  ep(0x81);
  vcs(2, 3, false); vsHead(3, 0x82);
  unc(1, "Y800", 3); frame(5, 1, 320, 200); frame(5, 2, 640, 400); frame(5, 3, 1280, 800); ep(0x82);
  vcs(4, 5, false); vsHead(5, 0x83);
  add({11, 0x24, 6, 1, 2, 0, 1, 0, 0, 0, 0}); frame(7, 1, 640, 360); frame(7, 2, 1280, 720); ep(0x83);
  add({9, 4, 6, 0, 1, 3, 0, 0, 0}); add({9, 0x21, 0x11, 1, 0, 1, 0x22, 40, 0}); add({7, 5, 0x85, 3, 0, 1, 1});
  Bytes h{9, 2}; p16(h, (int)c.size() + 9); h.insert(h.end(), {7, 1, 0, 0x80, 112});
  d.insert(d.end(), h.begin(), h.end());
  d.insert(d.end(), c.begin(), c.end());
  return d;
}

class MockOtter : public Transport {
 public:
  struct Stream { bool on = false; int fmt = 0, frm = 0; uint32_t interval = 333333; std::deque<Transfer*> q; Bytes cur; size_t pos = 0; int fid = 0; uint32_t n = 0; double next = 0; };
  std::function<Bytes(int ep, uint32_t n, int fmt, int frm)> makeFrame;   // liefert die Rohdaten eines Bildes
  std::function<void(int ep, uint32_t n, Bytes& payload, bool last)> tamper;
  int payload = 12288;
  std::string mode = "Close_range_mode Default";
  std::vector<std::string> modeNames{"Close_range_mode Default", "Long_range_mode Default", "Close_range_mode Binocular", "Long_range_mode Binocular"};
  std::map<uint32_t, int> props{{3, 0}, {18, 1}, {112, 1}, {164, 1}, {192, 0}, {2019, 0}, {2020, 0}, {2021, 7}, {2022, 7}, {2023, 7}, {2024, 2}};
  Bytes depthCalib, cameraParams, d2c;
  /// Wie der echte Otter: Tiefengesetz und Farbprofile hängen von der aktiven Betriebsart ab (Nahbereich: eigene Werte).
  bool real = false;
  Bytes depthCalibClose, d2cClose, profiles4035;
  std::map<std::string, int> modeFlags;
  std::vector<uint32_t> forbidden;     // protokollierte unzulässige Zugriffe
  bool busyOnce = true, unplugged = false, fast = false;
  int modeSwitches = 0, haltClears = 0;

  int control(uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, void* data, int len, int) override {
    std::lock_guard<std::mutex> l(mu);
    if (unplugged) return -ENODEV;
    auto* b = (uint8_t*)data;
    int iface = idx & 255, unit = idx >> 8, sel = val >> 8;
    if (unit == 0 && (iface == 1 || iface == 3 || iface == 5)) {      // Probe/Commit
      Stream& s = st[iface / 2];
      if (rq == 1) { if (b[2] < 1 || b[3] < 1) return -EPIPE; s.fmt = b[2]; s.frm = b[3]; s.interval = g32(b + 4); if (sel == 2) { s.on = true; s.next = nowSec(); s.cur.clear(); } return len; }
      memset(b, 0, len); b[0] = 1; b[2] = (uint8_t)s.fmt; b[3] = (uint8_t)s.frm;
      auto w = [&](int o, uint32_t v) { for (int i = 0; i < 4; i++) b[o + i] = (uint8_t)(v >> (8 * i)); };
      w(4, s.interval); w(18, 1280 * 800 * 2); w(22, payload);
      return len;
    }
    if (unit == 4) return rq == 1 ? xuSet(b, len) : xuGet(b, len);
    if (unit == 1 || unit == 3) {
      int key = iface << 16 | unit << 8 | sel;
      static const std::map<int, std::array<int, 4>> lim{{0x0104, {120, 14000, 1, 3000}}, {0x0304, {1000, 15000, 1, 1000}}, {0x0102, {0, 15, 1, 8}}};
      auto it = lim.find(unit << 8 | sel);
      if (it == lim.end()) return -EPIPE;
      if (!ctl.count(key)) ctl[key] = it->second[3];
      if (rq == 1) { int v = 0; for (int i = 0; i < len; i++) v |= b[i] << (8 * i); ctl[key] = v; return len; }
      int v = rq == 0x81 ? ctl[key] : rq == 0x82 ? it->second[0] : rq == 0x83 ? it->second[1] : rq == 0x84 ? it->second[2] : it->second[3];
      for (int i = 0; i < len; i++) b[i] = (uint8_t)(v >> (8 * i));
      return len;
    }
    return -EPIPE;
  }
  int submit(Transfer* t) override {
    std::lock_guard<std::mutex> l(mu);
    if (unplugged) return -ENODEV;
    if (t->interrupt) hid.push_back(t); else st[(t->endpoint & 15) - 1].q.push_back(t);
    return 0;
  }
  void cancel(Transfer* t) override {
    std::lock_guard<std::mutex> l(mu);
    auto rm = [&](std::deque<Transfer*>& q) { for (auto i = q.begin(); i != q.end(); ++i) if (*i == t) { q.erase(i); t->status = -ENOENT; t->actual = 0; done.push_back(t); return true; } return false; };
    if (!rm(hid)) for (auto& s : st) if (rm(s.q)) break;
  }
  Transfer* reap(int timeoutMs, bool* gone) override {
    double end = nowSec() + timeoutMs * 1e-3;
    for (;;) {
      {
        std::lock_guard<std::mutex> l(mu);
        if (!done.empty()) { auto* t = done.front(); done.pop_front(); return t; }
        if (unplugged) {
          for (auto& s : st) if (!s.q.empty()) { auto* t = s.q.front(); s.q.pop_front(); t->status = -ENODEV; t->actual = 0; if (gone) *gone = true; return t; }
          if (!hid.empty()) { auto* t = hid.front(); hid.pop_front(); t->status = -ENODEV; if (gone) *gone = true; return t; }
          if (gone) *gone = true;
          return nullptr;
        }
        if (Transfer* t = produce()) return t;
      }
      if (nowSec() > end) return nullptr;
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  }
  int clearHalt(uint8_t ep) override { std::lock_guard<std::mutex> l(mu); haltClears++; st[(ep & 15) - 1].on = false; return 0; }
  int setInterface(int, int) override { return 0; }
  void unplug() { std::lock_guard<std::mutex> l(mu); unplugged = true; }
  std::deque<Bytes> hidOut;
  void sendHid(Bytes b) { std::lock_guard<std::mutex> l(mu); hidOut.push_back(std::move(b)); }

  Bytes modeEntry(const std::string& n) const {
    Bytes e(52, 0);
    for (int i = 0; i < 16; i++) e[i] = (uint8_t)(n[i % n.size()] * 7 + i);
    memcpy(&e[16], n.data(), std::min<size_t>(n.size(), 31));
    auto it = modeFlags.find(n);
    e[48] = it != modeFlags.end() ? (uint8_t)it->second : n.find("Close_range_mode Default") == 0 ? 8 : 0;
    return e;
  }

 private:
  Transfer* produce() {
    if (!hid.empty() && !hidOut.empty()) {
      auto* t = hid.front(); hid.pop_front();
      auto& b = hidOut.front(); memcpy(t->buf.data(), b.data(), std::min(b.size(), t->buf.size())); t->actual = (int)b.size(); t->status = 0;
      hidOut.pop_front();
      return t;
    }
    for (int k = 0; k < 3; k++) {
      Stream& s = st[(k + rr) % 3];
      int i = (k + rr) % 3;
      if (!s.on || s.q.empty() || !makeFrame) continue;
      if (s.cur.empty()) {
        if (!fast && nowSec() < s.next) continue;
        s.cur = makeFrame(0x81 + i, s.n, s.fmt, s.frm);
        s.pos = 0; s.fid ^= 1; s.n++;
        s.next += s.interval * 1e-7;
        if (s.cur.empty()) continue;
      }
      auto* t = s.q.front(); s.q.pop_front();
      size_t dl = std::min<size_t>(payload - 12, s.cur.size() - s.pos);
      bool last = s.pos + dl == s.cur.size();
      Bytes p{12, (uint8_t)(0x8C | s.fid | (last ? 2 : 0))};
      p32(p, s.n * (s.interval / 10)); p32(p, 0); p16(p, 0);
      p.insert(p.end(), s.cur.begin() + s.pos, s.cur.begin() + s.pos + dl);
      if (tamper) tamper(0x81 + i, s.n - 1, p, last);
      memcpy(t->buf.data(), p.data(), p.size());
      t->actual = (int)p.size(); t->status = 0;
      s.pos += dl;
      if (last) s.cur.clear();
      rr = (rr + 1) % 3;
      return t;
    }
    return nullptr;
  }
  int xuSet(const uint8_t* b, int len) {
    if ((b[0] | b[1] << 8) != 0x4D47) return -EPIPE;
    int op = b[4] | b[5] << 8, id = b[6] | b[7] << 8;
    uint32_t a = g32(b + 8);
    int status = 0;
    Bytes r;
    if (busyOnce) { busyOnce = false; status = 3; }
    else switch (op) {
      case 1: if (props.count(a)) { p32(r, props[a]); p32(r, a >= 2021 && a <= 2024 ? 10 : a == 164 ? 6 : a == 192 ? 4 : 1); p32(r, 0); p32(r, 0); p32(r, 1); } else status = 2; break;
      case 2: if (props.count(a)) props[a] = (int)g32(b + 12); else status = 2; break;
      case 3:
        if (a == 1044) forbidden.push_back(a);
        if (a == 1000) { r.assign(132, 0); memcpy(&r[0], "1.2.2", 5); memcpy(&r[16], "1.0", 3); memcpy(&r[48], "MX6600", 6); memcpy(&r[80], "TEST", 4); memcpy(&r[100], "CR-Scan Otter", 13); }
        else if (a == 1043) r = modeEntry(mode); else status = 2;
        break;
      case 27: if (a == 1043) { p16(r, 0); auto e = modeEntry(mode); r.insert(r.end(), e.begin(), e.end()); } else status = 2; break;
      case 28: { if (a != 1043) { forbidden.push_back(a); status = 4; break; }
        Bytes e(b + 14, b + 66); status = 1;
        for (auto& n : modeNames) if (modeEntry(n) == e) { for (auto& s : st) if (s.on) status = 4; if (status == 1) { mode = n; status = 0; modeSwitches++; } }
        break; }
      case 29: { auto& l = list(a); if (l.empty()) status = 2; else { p16(r, a == 4026 ? 1 : 0); p32(r, (uint32_t)l.size()); } break; }
      case 30: { auto& l = list(a); uint32_t o = g32(b + 12), n = g32(b + 16); if (o + n > l.size()) status = 1; else r.assign(l.begin() + o, l.begin() + o + n); break; }
      case 31: break;
      // ältere Lesefolge (17/18/19) und Kalibrierspeicher (25): nur lesend, der Nachbau kennt die Liste 4035
      case 17: { auto& l = list(a); if (l.empty()) status = 2; else p32(r, (uint32_t)l.size()); break; }
      case 18: { auto& l = list(a); uint32_t o = g32(b + 12), n = g32(b + 16); if (o + n > l.size()) status = 1; else r.assign(l.begin() + o, l.begin() + o + n); break; }
      case 19: break;
      case 25: status = 2; break;
      default: forbidden.push_back(op); status = 2;
    }
    reply.clear();
    if (r.size() & 1) r.push_back(0);
    p16(reply, 0x4252); p16(reply, (int)(r.size() + 2) / 2); p16(reply, op); p16(reply, id); p16(reply, status);
    reply.insert(reply.end(), r.begin(), r.end());
    delay = 2;   // Antwort erst beim dritten Lesen fertig
    return len;
  }
  Bytes& list(uint32_t id) {
    static Bytes none; static Bytes modes;
    if (id == 4034) { modes.clear(); for (auto& n : modeNames) { auto e = modeEntry(n); modes.insert(modes.end(), e.begin(), e.end()); } return modes; }
    const bool close = real && mode.find("Close_range") == 0;
    if (id == 4026) return close ? depthCalibClose : depthCalib;
    if (id == 4027) return cameraParams;
    if (id == 4024) return close ? d2cClose : d2c;
    if (id == 4035) return profiles4035;
    return none;
  }
  int xuGet(uint8_t* b, int len) {
    memset(b, 0, len);
    if (delay-- > 0) return len;
    memcpy(b, reply.data(), std::min<size_t>(reply.size(), len));
    return len;
  }
  std::mutex mu;
  Stream st[3];
  std::deque<Transfer*> hid, done;
  std::map<int, int> ctl;
  Bytes reply;
  int delay = 0, rr = 0;
};

/// Kalibrierdaten im Format des Scanners; Werkssystem = horizontal gespiegelt.
inline void setCalibration(MockOtter& m, float baseline = 30, float focal = 1100, float dispOff = 12.5f) {
  Bytes d; p32(d, 0); pf(d, baseline); pf(d, 200); pf(d, focal); pf(d, 1.f); pf(d, dispOff); p32(d, 0);
  m.depthCalib = d;
  Bytes c;
  pf(c, focal); pf(c, focal); pf(c, 646.25f); pf(c, 399.5f); p16(c, 1280); p16(c, 800);
  pf(c, 1000); pf(c, 1001); pf(c, 633.f); pf(c, 402.f); p16(c, 1280); p16(c, 800);
  for (int i = 0; i < 8; i++) pf(c, 0);
  const float cd[8] = {0.02f, -0.03f, 0, 0, 0, 0, 0.0004f, -0.0007f};
  for (float v : cd) pf(c, v);
  Mat3f R; R = Eigen::AngleAxisf(0.01f, Vec3f(0.2f, 1, 0.1f).normalized());
  for (int i = 0; i < 9; i++) pf(c, R(i / 3, i % 3));
  pf(c, 14.f); pf(c, 0.3f); pf(c, -1.1f);
  m.cameraParams = c;
  Bytes p; p16(p, 1280); p16(p, 720); p16(p, 1280); p16(p, 800); p.push_back(1); p.push_back(0); pf(p, 1.f); p16(p, 0); p16(p, -40 & 0xffff); p16(p, 0); p16(p, -40 & 0xffff);
  m.d2c = p;
}
/// Verhält sich wie der echte CR-Scan Otter (Firmware 1.1.6): fünf Betriebsarten, „Close_range_mode Binocular“ beim Anstecken,
/// echte Kameradaten und Farbprofile; das Tiefengesetz des Fernbereichs stammt vom echten Gerät, das des Nahbereichs von einem Schwestergerät.
inline void setOtterCalibration(MockOtter& m) {
  using namespace fixture;
  m.real = true;
  m.modeNames = {"Close_range_mode Binocular", "Long_range_mode Binocular", "Close_range_mode Default", "Long_range_mode Default", "Grid_of_Dots Calibration"};
  m.modeFlags = {{"Close_range_mode Binocular", 0x0a}, {"Long_range_mode Binocular", 0x2a}, {"Close_range_mode Default", 0x08}, {"Long_range_mode Default", 0x28}, {"Grid_of_Dots Calibration", 0x0e}};
  m.mode = "Close_range_mode Binocular";
  m.depthCalib.assign(kDepthLong, kDepthLong + sizeof kDepthLong);
  m.cameraParams.assign(kCameras, kCameras + sizeof kCameras);
  m.d2c.assign(kProfilesLong, kProfilesLong + sizeof kProfilesLong);
  // Nahbereich: Basis 50,09 mm und Versatz 640 px (Werte eines anderen Geräts dieser Baureihe, dort am echten Scanner gemessen)
  Bytes d; p32(d, 1); pf(d, 50.0866f); pf(d, 123.56f); pf(d, 1578.8927f); pf(d, 1.f); pf(d, 640.f); p32(d, 0);
  m.depthCalibClose = d;
  m.d2cClose = m.d2c;
  for (size_t o = 0; o + 22 <= m.d2cClose.size(); o += 22) m.d2cClose[o + 9] = 2;
  for (int i = 0; i < 4; i++) { Bytes e{(uint8_t)(i < 2 ? 6 : 7), 0, 0, 0, 1, 0, 0, 0}; p32(e, i % 2 ? 640 : 1280); p32(e, i % 2 ? 400 : 800); p32(e, 30); m.profiles4035.insert(m.profiles4035.end(), e.begin(), e.end()); }
}
}  // namespace mock

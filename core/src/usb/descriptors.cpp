#include "usb/descriptors.h"

#include <algorithm>
#include <cstring>

#include "base/types.h"

namespace scany::usb {
namespace {
uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | p[1] << 8); }
uint32_t u32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
Fmt fmtFromGuid(const uint8_t* g) {
  char c[5] = {(char)g[0], (char)g[1], (char)g[2], (char)g[3], 0};
  if (!strcmp(c, "Y800") || !strcmp(c, "Y8  ") || !strcmp(c, "GREY") || u32(g) == 0x32) return Fmt::Grey;
  if (!strcmp(c, "Y10 ")) return Fmt::Y10;
  if (!strcmp(c, "Y14 ")) return Fmt::Y14;
  if (!strcmp(c, "Y16 ")) return Fmt::Y16;
  if (!strcmp(c, "MJPG")) return Fmt::Mjpg;
  if (!strcmp(c, "YUY2") || !strcmp(c, "YUYV")) return Fmt::Yuyv;
  return Fmt::Unknown;
}
uint32_t bits(const uint8_t* p, int n) { uint32_t v = 0; for (int k = 0; k < n && k < 4; k++) v |= (uint32_t)p[k] << (8 * k); return v; }
}  // namespace

const char* fmtName(Fmt f) {
  switch (f) {
    case Fmt::Grey: return "GREY";
    case Fmt::Y10: return "Y10";
    case Fmt::Y14: return "Y14";
    case Fmt::Y16: return "Y16";
    case Fmt::Mjpg: return "MJPG";
    case Fmt::Yuyv: return "YUYV";
    default: return "?";
  }
}

DeviceDesc parseDescriptors(const uint8_t* d, size_t n) {
  DeviceDesc out;
  if (n < 18 || d[1] != 1) throw Error("USB-Deskriptoren unlesbar");
  out.bcdUsb = u16(d + 2);
  out.vid = u16(d + 8);
  out.pid = u16(d + 10);
  out.bcdDevice = u16(d + 12);
  int iface = -1, cls = 0, sub = 0, alt = 0;
  VideoControl* vc = nullptr;
  VideoStreaming* vs = nullptr;
  Fmt curFmt = Fmt::Unknown;
  int curFmtIdx = 0;
  bool firstConfig = true;
  for (size_t i = d[0]; i + 2 <= n;) {
    const uint8_t* p = d + i;
    int len = p[0], type = p[1];
    if (len < 2 || i + len > n) break;
    if (type == 2 && len >= 9) {
      if (!firstConfig) break;
      firstConfig = false;
      out.maxPowerMa = p[8] * (out.bcdUsb >= 0x0300 ? 8 : 2);
    } else if (type == 4 && len >= 9) {
      iface = p[2]; alt = p[3]; cls = p[5]; sub = p[6];
      vc = nullptr; vs = nullptr;
      if (alt == 0) {
        out.interfaces.push_back(iface);
        if (cls == 14 && sub == 1) { out.vcs.emplace_back(); out.vcs.back().iface = iface; }
        if (cls == 14 && sub == 2) { out.vss.emplace_back(); out.vss.back().iface = iface; }
        if (cls == 3) { out.hids.emplace_back(); out.hids.back().iface = iface; }
      }
      if (cls == 14 && sub == 1 && !out.vcs.empty()) vc = &out.vcs.back();
      if (cls == 14 && sub == 2 && !out.vss.empty()) vs = &out.vss.back();
      curFmt = Fmt::Unknown;
    } else if (type == 5 && len >= 7) {
      if (vs && vs->iface == iface && (p[2] & 0x80)) {
        int xfer = p[3] & 3;
        if (xfer == 2 || !vs->endpoint) { vs->endpoint = p[2]; vs->bulk = xfer == 2; vs->maxPacket = u16(p + 4) & 0x7ff; if (xfer == 2) vs->maxPacket = u16(p + 4); }
      }
      if (cls == 3 && !out.hids.empty() && out.hids.back().iface == iface && (p[2] & 0x80) && (p[3] & 3) == 3)
        out.hids.back() = {iface, p[2], u16(p + 4) & 0x7ff, p[6]};
    } else if (type == 0x24 && len >= 3) {
      int st = p[2];
      if (vc) {
        if (st == 1 && len >= 12) {
          vc->bcdUvc = u16(p + 3);
          for (int k = 0; k < p[11] && 12 + k < len; k++) vc->vsIfaces.push_back(p[12 + k]);
        } else if (st == 2 && len >= 8 && u16(p + 4) == 0x0201 && !vc->cameraTerminal) {
          vc->cameraTerminal = p[3];
          if (len >= 15) vc->ctControls = bits(p + 15, std::min<int>(p[14], len - 15));
        } else if (st == 5 && len >= 8 && !vc->processingUnit) {
          vc->processingUnit = p[3];
          vc->puControls = bits(p + 8, std::min<int>(p[7], len - 8));
        } else if (st == 6 && len >= 22) {
          ExtUnit x;
          x.id = p[3];
          memcpy(x.guid.data(), p + 4, 16);
          x.numControls = p[20];
          vc->xus.push_back(x);
        }
      } else if (vs) {
        if (st == 1 && len >= 7 && !vs->endpoint) vs->endpoint = p[6];
        else if ((st == 4 || st == 0x10) && len >= 21) { curFmtIdx = p[3]; curFmt = fmtFromGuid(p + 5); }
        else if (st == 6 && len >= 4) { curFmtIdx = p[3]; curFmt = Fmt::Mjpg; }
        else if ((st == 5 || st == 7 || st == 0x11) && len >= 26) {
          FrameMode m{curFmt, curFmtIdx, p[3], u16(p + 5), u16(p + 7), {}, 0};
          int cnt = st == 0x11 ? p[21] : p[25];
          if (st != 0x11) m.maxBuf = u32(p + 17);
          for (int k = 0; k < cnt && 26 + 4 * k + 4 <= len; k++) m.intervals.push_back(u32(p + 26 + 4 * k));
          if (!cnt && len >= 38) { m.intervals.push_back(u32(p + 26)); m.intervals.push_back(u32(p + 30)); }  // kontinuierlich: min, max
          if (curFmt != Fmt::Unknown && !m.intervals.empty()) vs->modes.push_back(std::move(m));
        }
      }
    }
    i += len;
  }
  if (out.interfaces.empty()) throw Error("USB-Deskriptoren enthalten keine Schnittstellen");
  return out;
}

std::string DeviceDesc::summary() const {
  char b[256];
  snprintf(b, sizeof b, "%04x:%04x USB %x.%02x, %d mA", vid, pid, bcdUsb >> 8, bcdUsb & 0xff, maxPowerMa);
  std::string s = b;
  for (auto& v : vcs) {
    snprintf(b, sizeof b, "\nVC%d UVC %x CT%d(%x) PU%d(%x)", v.iface, v.bcdUvc, v.cameraTerminal, v.ctControls, v.processingUnit, v.puControls);
    s += b;
    for (auto& x : v.xus) { snprintf(b, sizeof b, " XU%d", x.id); s += b; }
  }
  for (auto& v : vss) {
    snprintf(b, sizeof b, "\nVS%d EP%02x %s %d:", v.iface, v.endpoint, v.bulk ? "Bulk" : "Iso", v.maxPacket);
    s += b;
    for (auto& m : v.modes) {
      snprintf(b, sizeof b, " %s %dx%d@%d", fmtName(m.fmt), m.w, m.h, (int)(1e7 / *std::min_element(m.intervals.begin(), m.intervals.end()) + .5));
      s += b;
    }
  }
  for (auto& h : hids) { snprintf(b, sizeof b, "\nHID%d EP%02x %d", h.iface, h.endpoint, h.maxPacket); s += b; }
  return s;
}
}  // namespace scany::usb

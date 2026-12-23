#include "usb/otter.h"

#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

#include "base/log.h"

namespace scany::usb {
void freeTransferImpl(Transfer* t);
namespace {
const Model kModels[] = {
    {0x06DA, "CR-Scan Otter", 110, 400, 180, 1200, false},
    {0x0C04, "CR-Scan Otter Lite", 110, 400, 180, 1200, false},
    {0x0C09, "CR-Scan Otter Lite", 110, 400, 180, 1200, false},
    {0x069C, "CR-Scan Ferret", 150, 700, 150, 700, false},
    {0x06A1, "CR-Scan Ferret Pro", 150, 700, 150, 700, false},
    {0x06A8, "CR-Scan Raptor", 150, 400, 170, 1000, false},
};
uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | p[1] << 8); }
int16_t i16(const uint8_t* p) { return (int16_t)u16(p); }
uint64_t u64(const uint8_t* p) { uint64_t v; memcpy(&v, p, 8); return v; }
const uint8_t kXuGuid[16] = {0xa1, 0x51, 0x57, 0xa5, 0xc5, 0xf3, 0x5e, 0x4a, 0x8d, 0x5a, 0x68, 0x54, 0xb8, 0xfa, 0x27, 0x16};
}  // namespace

const Model* findModel(uint16_t vid, uint16_t pid) {
  if (vid != 0x2BC5) return nullptr;
  for (auto& m : kModels) if (m.pid == pid) return &m;
  return nullptr;
}

Otter::Otter(std::unique_ptr<Transport> t, DeviceDesc d) : t_(std::move(t)), d_(std::move(d)) {
  model_ = findModel(d_.vid, d_.pid);
  int iface = -1, unit = 0;
  for (auto& v : d_.vcs)
    for (auto& x : v.xus)
      if (iface < 0 || !memcmp(x.guid.data(), kXuGuid, 16)) { iface = v.iface; unit = x.id; if (!memcmp(x.guid.data(), kXuGuid, 16)) goto found; }
found:
  if (iface >= 0) xu_ = std::make_unique<OrbbecXu>(*t_, iface, unit);
  run_ = true;
  th_ = std::thread([this] { loop(); });
}

Otter::~Otter() {
  stop();
  // Eingabeberichte beenden
  for (auto& x : hid_) t_->cancel(x.get());
  double end = nowSec() + 0.8;
  while (hidOut_ > 0 && !gone_ && nowSec() < end) usleep(5000);
  run_ = false;
  if (th_.joinable()) th_.join();
  if (hidOut_ == 0) for (auto& x : hid_) freeTransferImpl(x.get());
  else for (auto& x : hid_) (void)x.release();
}

void Otter::loop() {
  setpriority(PRIO_PROCESS, 0, -19);  // auf Android für App-Threads erlaubt (URGENT_AUDIO); schlägt sonst folgenlos fehl
  while (run_) {
    bool gone = false;
    Transfer* x = t_->reap(100, &gone);
    if (gone && !gone_) { gone_ = true; LOGW("otter", "Verbindung zum Scanner verloren"); }
    if (!x) { if (gone_) usleep(20000); continue; }
    if (x->interrupt) {
      if (x->status == 0) onHid(x->buf.data(), x->actual);
      if (run_ && !gone_ && x->status != -ENOENT && x->status != -ENODEV && x->status != -ESHUTDOWN && t_->submit(x) == 0) continue;
      hidOut_--;
    } else if (x->user) {
      ((UvcStream*)x->user)->onComplete(x);
    }
  }
}

void Otter::identify() {
  LOGI("otter", "%s", d_.summary().c_str());
  if (!xu_) throw Error("Der Scanner meldet keine Steuerschnittstelle (Extension Unit).");
  std::optional<DeviceVersion> v;
  for (int i = 0; i < 3 && !v; i++) { v = xu_->version(); if (!v) usleep(150000); }
  if (gone_) throw Error("Scanner wurde getrennt");
  if (!v) throw Error("Der Scanner antwortet nicht auf Steuerbefehle. Bitte neu einstecken und die Stromversorgung prüfen.");
  ver_ = *v;
  LOGI("otter", "Firmware %s, Hardware %s, Chip %s, Name %s", ver_.firmware.c_str(), ver_.hardware.c_str(), ver_.depthChip.c_str(), ver_.name.c_str());
  modes_ = xu_->depthModes();
  curMode_ = xu_->currentDepthMode();
  for (auto& m : modes_) LOGI("otter", "Betriebsart %s%s (0x%x)", m.name.c_str(), m.name == curMode_ ? " *" : "", m.option);
  for (uint32_t id : {PropIrMirror, PropIrRightMirror, PropEmitter, PropStrobe, PropIrFlood, PropRingLed, PropButtonLed, PropFillLight, PropLaserEnable, PropGyroOn, PropAccelOn, PropGyroOdr,
                      PropAccelOdr, PropGyroRange, PropAccelRange, PropIrAe, PropIrExposure, PropIrGain}) {
    auto p = xu_->getProp(id);
    if (p) { props_[id] = *p; LOGI("otter", "Eigenschaft %u = %d (%d..%d)", id, p->cur, p->min, p->max); }
  }
  probeControls();
}
bool Otter::propSupported(uint32_t id) const { return props_.count(id) > 0; }

bool Otter::uvcGet(uint8_t rq, int iface, int unit, int sel, int size, int* out) {
  uint8_t b[4] = {};
  int r = t_->control(0xA1, rq, (uint16_t)(sel << 8), (uint16_t)(unit << 8 | iface), b, size, 500);
  if (r < size) return false;
  int v = 0;
  for (int i = 0; i < size; i++) v |= b[i] << (8 * i);
  if (size == 2) v = (int16_t)v;
  *out = v;
  return true;
}
bool Otter::uvcSet(int iface, int unit, int sel, int size, int v) {
  uint8_t b[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
  return t_->control(0x21, 0x01, (uint16_t)(sel << 8), (uint16_t)(unit << 8 | iface), b, size, 500) >= 0;
}

void Otter::probeControls() {
  ctl_.clear();
  auto addUvc = [&](const char* key, const char* label, int iface, bool camera, int bit, int sel, int size, bool sw = false) {
    auto* v = d_.vc(iface);
    if (!v || control(key)) return;
    int unit = camera ? v->cameraTerminal : v->processingUnit;
    if (!unit) return;
    (void)bit;  // Bitmaske ist bei diesen Geräten nicht zuverlässig -> direkt abfragen
    Control c;
    c.kind = camera ? Control::CameraTerminal : Control::ProcessingUnit;
    c.key = key; c.label = label; c.iface = iface; c.unit = unit; c.sel = sel; c.size = size;
    if (!uvcGet(0x81, iface, unit, sel, size, &c.value)) return;
    if (sw) { c.min = 0; c.max = 1; c.step = 1; uvcGet(0x87, iface, unit, sel, size, &c.def); }
    else {
      if (!uvcGet(0x82, iface, unit, sel, size, &c.min) || !uvcGet(0x83, iface, unit, sel, size, &c.max) || c.max <= c.min) return;
      if (!uvcGet(0x84, iface, unit, sel, size, &c.step) || c.step < 1) c.step = 1;
      uvcGet(0x87, iface, unit, sel, size, &c.def);
    }
    ctl_.push_back(c);
  };
  auto addProp = [&](const char* key, const char* label, uint32_t id) {
    auto it = props_.find(id);
    if (it == props_.end() || control(key)) return;
    Control c;
    c.kind = Control::Property; c.key = key; c.label = label; c.prop = id;
    c.min = it->second.min; c.max = it->second.max; c.def = it->second.def; c.value = it->second.cur; c.step = it->second.step;
    if (c.max > c.min) ctl_.push_back(c);
  };
  int vcDepth = d_.vcs.empty() ? -1 : d_.vcs[0].iface;
  int vcIr = d_.vcs.size() > 1 ? d_.vcs[1].iface : -1;
  int vcCol = d_.vcs.size() > 2 ? d_.vcs[2].iface : -1;
  addUvc("irExposure", "IR-Belichtung", vcDepth, true, 3, 0x04, 4);
  addUvc("irExposure", "IR-Belichtung", vcIr, true, 3, 0x04, 4);
  addProp("irExposure", "IR-Belichtung", PropIrExposure);
  addUvc("irGain", "IR-Verstärkung", vcDepth, false, 9, 0x04, 2);
  addUvc("irGain", "IR-Verstärkung", vcIr, false, 9, 0x04, 2);
  addProp("irGain", "IR-Verstärkung", PropIrGain);
  addUvc("irAuto", "IR-Automatik (Scanner)", vcIr, true, 1, 0x02, 1, true);
  addProp("irAuto", "IR-Automatik (Scanner)", PropIrAe);
  addUvc("colorAuto", "Farbbelichtung automatisch", vcCol, true, 1, 0x02, 1, true);
  addUvc("colorExposure", "Farbbelichtung", vcCol, true, 3, 0x04, 4);
  addUvc("colorGain", "Farbverstärkung", vcCol, false, 9, 0x04, 2);
  addUvc("wbAuto", "Weissabgleich automatisch", vcCol, false, 12, 0x0B, 1, true);
  addUvc("wb", "Farbtemperatur", vcCol, false, 6, 0x0A, 2);
  addUvc("colorBrightness", "Helligkeit", vcCol, false, 0, 0x02, 2);
  addUvc("colorContrast", "Kontrast", vcCol, false, 1, 0x03, 2);
  addProp("fillLight", "Fülllicht", PropFillLight);
  addProp("irFlood", "IR-Fluter", PropIrFlood);
  for (auto& c : ctl_) {
    // AE-Modus der Kamera ist eine Bitmaske: 1 = manuell, 2/8 = automatisch
    if (c.kind == Control::CameraTerminal && c.sel == 0x02) c.value = c.value != 1;
    LOGI("otter", "Regler %s = %d (%d..%d, Standard %d)", c.key.c_str(), c.value, c.min, c.max, c.def);
  }
}
Control* Otter::control(const std::string& key) { for (auto& c : ctl_) if (c.key == key) return &c; return nullptr; }

bool Otter::setControl(const std::string& key, int v) {
  Control* c = control(key);
  if (!c || gone_) return false;
  v = std::clamp(v, c->min, c->max);
  bool ok;
  if (c->kind == Control::Property) ok = xu_->setProp(c->prop, v) == 0;
  else if (c->kind == Control::CameraTerminal && c->sel == 0x02) {
    ok = false;
    if (v) { for (int m : {8, 2, 4, 0}) if ((ok = uvcSet(c->iface, c->unit, c->sel, 1, m))) break; }   // je nach Gerät 8 (Blendenpriorität) oder 2
    else ok = uvcSet(c->iface, c->unit, c->sel, 1, 1);
  } else ok = uvcSet(c->iface, c->unit, c->sel, c->size, v);
  if (ok) c->value = v;
  else LOGW("otter", "Regler %s = %d abgelehnt", key.c_str(), v);
  return ok;
}
int Otter::readControl(const std::string& key) {
  Control* c = control(key);
  if (!c) return 0;
  if (gone_) return c->value;
  int v = c->value;
  if (c->kind == Control::Property) { if (auto p = xu_->getProp(c->prop)) v = p->cur; }
  else if (uvcGet(0x81, c->iface, c->unit, c->sel, c->size, &v)) { if (c->kind == Control::CameraTerminal && c->sel == 0x02) v = v != 1; }
  return c->value = v;
}

bool Otter::hasMode(const std::string& range, const std::string& kind) const {
  for (auto& m : modes_) if (m.name.find(range) != std::string::npos && m.name.find(kind) != std::string::npos) return true;
  return false;
}
bool Otter::selectMode(const std::string& range, const std::string& kind) {
  if (streaming_) throw Error("Betriebsart kann nur ohne laufende Kameras gewechselt werden");
  for (auto& m : modes_) {
    if (m.name.find(range) == std::string::npos || m.name.find(kind) == std::string::npos) continue;
    if (m.name == curMode_) return false;
    int s = xu_->setDepthMode(m);
    if (s != 0) throw Error("Betriebsart „" + m.name + "“ wurde abgelehnt (Status " + std::to_string(s) + ")");
    LOGI("otter", "Betriebsart %s -> %s", curMode_.c_str(), m.name.c_str());
    curMode_ = m.name;
    // Der Scanner lädt danach seinen Tiefenchip neu
    for (int i = 0; i < 12 && !gone_; i++) usleep(50000);
    if (!gone_) { auto n = xu_->currentDepthMode(); if (!n.empty()) curMode_ = n; }
    return true;
  }
  throw Error("Der Scanner kennt die Betriebsart " + range + " / " + kind + " nicht");
}
FactoryCalib Otter::readCalibration() {
  FactoryCalib f;
  f.mode = curMode_;
  for (int i = 0; i < 3 && !gone_; i++) {
    if (f.depth.empty()) f.depth = xu_->depthCalib();
    if (f.cameras.empty()) f.cameras = xu_->cameraParams();
    if (f.profiles.empty()) f.profiles = xu_->d2cProfiles();
    if (!f.depth.empty() && !f.cameras.empty() && !f.profiles.empty()) break;
    usleep(100000);
  }
  for (auto& c : f.depth) LOGI("calib", "Tiefe: Basis %.4f Brennweite %.3f Einheit %.5f Versatz %.4f", c.baseline, c.focal, c.unit, c.dispOffset);
  for (auto& c : f.cameras)
    LOGI("calib", "Kamera T[%dx%d f %.2f %.2f c %.2f %.2f] F[%dx%d f %.2f %.2f c %.2f %.2f] T %.2f %.2f %.2f", c.depth.w, c.depth.h, c.depth.fx, c.depth.fy,
         c.depth.cx, c.depth.cy, c.color.w, c.color.h, c.color.fx, c.color.fy, c.color.cx, c.color.cy, c.T[0], c.T[1], c.T[2]);
  return f;
}

void Otter::setLaser(bool on) {
  for (uint32_t id : {PropEmitter, PropLaserEnable}) if (props_.count(id) && props_[id].max >= 1) xu_->setProp(id, on ? 1 : 0);
}
void Otter::setRingLed(int s) {
  if (ring_ == s || gone_ || !props_.count(PropRingLed)) return;
  ring_ = s;
  xu_->setProp(PropRingLed, s);
}

void Otter::start(const StreamPlan& p, FrameCb f) {
  std::lock_guard<std::mutex> l(opMu_);
  if (streaming_) return;
  if (d_.vss.empty()) throw Error("Keine Kamera-Schnittstellen gefunden");
  fcb_ = std::move(f);
  setLaser(true);
  const StreamConfig* cfg[3] = {&p.depth, &p.ir, &p.color};
  const char* tag[3] = {"Tiefe", "IR", "Farbe"};
  try {
    for (int i = 0; i < 3; i++) {
      {
        std::lock_guard<std::mutex> q(sMu_);
        s_[i].reset();
        if (cfg[i]->fmt == Fmt::Unknown || i >= (int)d_.vss.size()) continue;
        s_[i] = std::make_unique<UvcStream>(*t_, d_, d_.vss[i].iface, tag[i]);
      }
      StreamId id = (StreamId)i;
      streaming_ = true;
      s_[i]->start(*cfg[i], [this, id](FramePtr fr) { if (fcb_) fcb_(id, std::move(fr)); });
    }
  } catch (...) {
    streaming_ = true;
    // teilweise gestartete Ströme sauber beenden
    for (auto& s : s_) if (s) s->beginStop();
    double end = nowSec() + 1;
    for (auto& s : s_) while (s && !s->drained() && !gone_ && nowSec() < end) usleep(3000);
    for (auto& s : s_) if (s) { s->finishStop(!gone_); std::lock_guard<std::mutex> q(sMu_); s.reset(); }
    streaming_ = false;
    throw;
  }
}
void Otter::stop() {
  std::lock_guard<std::mutex> l(opMu_);
  if (!streaming_) return;
  for (auto& s : s_) if (s) s->beginStop();
  double end = nowSec() + 1.5;
  for (auto& s : s_) while (s && !s->drained() && !gone_ && nowSec() < end) usleep(3000);
  for (auto& s : s_) if (s) s->finishStop(!gone_);
  streaming_ = false;
  { std::lock_guard<std::mutex> q(sMu_); for (auto& s : s_) s.reset(); }
  if (!gone_) setLaser(false);
}
StreamStats Otter::stats(StreamId s) const { std::lock_guard<std::mutex> q(sMu_); auto& p = s_[(int)s]; return streaming_ && p ? p->stats() : StreamStats{}; }
StreamConfig Otter::config(StreamId s) const { std::lock_guard<std::mutex> q(sMu_); auto& p = s_[(int)s]; return p ? p->config() : StreamConfig{}; }

void Otter::startImu(ImuCb i, ButtonCb b) {
  icb_ = std::move(i);
  bcb_ = std::move(b);
  if (!hid_.empty() || d_.hids.empty() || !d_.hids[0].endpoint) return;
  auto range = [&](uint32_t id, int want) {
    auto it = props_.find(id);
    if (it == props_.end()) return 0;
    if (want >= it->second.min && want <= it->second.max && it->second.cur != want && xu_->setProp(id, want) == 0) it->second.cur = want;
    return it->second.cur;
  };
  range(PropGyroOdr, 8); range(PropAccelOdr, 8);  // 200 Hz
  int g = range(PropGyroRange, 7), a = range(PropAccelRange, 2);
  static const float dps[] = {0, 16, 31, 62, 125, 250, 500, 1000, 2000}, gs[] = {0, 2, 4, 8, 16};
  if (g >= 1 && g <= 8) gyroScale_ = dps[g] / 32768 * 0.017453293f;
  if (a >= 1 && a <= 4) accelScale_ = gs[a] / 32768 * 9.80665f;
  range(PropGyroOn, 1); range(PropAccelOn, 1);
  int n = std::max(64, d_.hids[0].maxPacket);
  for (int k = 0; k < 8; k++) {
    auto x = std::make_unique<Transfer>();
    x->endpoint = d_.hids[0].endpoint;
    x->interrupt = true;
    x->buf.resize(n);
    int e = t_->submit(x.get());
    if (e < 0) { LOGW("imu", "Interrupt-Anforderung abgelehnt (%d)", e); break; }
    hidOut_++;
    hid_.push_back(std::move(x));
  }
}

void Otter::onHid(const uint8_t* d, int n) {
  double now = nowSec();
  if (n < 8) return;
  if (d[0] == 0x01) {
    int group = d[2] ? d[2] : 24, count = d[3];
    ImuSample s[16];
    int m = 0;
    for (int k = 0; k < count && 8 + (k + 1) * group <= n && m < 16 && group >= 24; k++) {
      const uint8_t* p = d + 8 + k * group;
      ImuSample& q = s[m++];
      for (int i = 0; i < 3; i++) { q.accel[i] = i16(p + 2 + 2 * i) * accelScale_; q.gyro[i] = i16(p + 8 + 2 * i) * gyroScale_; }
      q.temp = i16(p + 14) / 128.f;
      q.t = (double)u64(p + 16);   // zunächst Gerätezeit in µs
    }
    if (m) {   // der jüngste Wert des Berichts bestimmt den Uhrenversatz
      double dev = s[m - 1].t, host = imuClock_.map((uint64_t)dev, now);
      for (int k = 0; k < m; k++) s[k].t = host + (s[k].t - dev) * 1e-6;
    }
    if (m) { imuReports_++; if (icb_) icb_(s, m); }
  } else if (d[0] == 0x02 && n >= 20) {
    uint32_t seq = u16(d + 12) | (uint32_t)u16(d + 14) << 16;
    if (u16(d + 8) == 0x4321 && seq != lastBtn_) {
      lastBtn_ = seq;
      ButtonEvent e{u16(d + 16), u16(d + 18), seq};
      LOGI("otter", "Taste %d Aktion %d", e.code, e.action);
      if (bcb_) bcb_(e);
    }
  }
}
}  // namespace scany::usb

#include "recon/session.h"

#include <dirent.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>

#include <Eigen/Eigenvalues>

#include "base/log.h"
#include "base/parallel.h"
#include "geom/mesh_ops.h"
#include "io/mesh_io.h"
#include "reg/registration.h"

namespace scany {
using namespace usb;
namespace {
float rotAngle(const Mat3f& R) { return std::acos(std::clamp((R.trace() - 1) * 0.5f, -1.f, 1.f)); }
void writeFile(const std::string& p, const void* d, size_t n) { if (FILE* f = fopen(p.c_str(), "wb")) { fwrite(d, 1, n, f); fclose(f); } }
std::string readFile(const std::string& p) { std::string s; if (FILE* f = fopen(p.c_str(), "rb")) { char b[4096]; size_t n; while ((n = fread(b, 1, sizeof b, f)) > 0) s.append(b, n); fclose(f); } return s; }
Json ok() { return Json::object(); }
}  // namespace

ScanConfig ScanConfig::fromJson(const Json& j, const ScanConfig& b) {
  ScanConfig c = b;
  c.mode = j["mode"].s(c.mode); c.size = j["size"].s(c.size); c.track = j["track"].s(c.track); c.accuracy = j["accuracy"].s(c.accuracy);
  c.depthSource = j["depthSource"].s(c.depthSource); c.voxel = j["voxel"].f(c.voxel); c.fps = std::clamp(j["fps"].i(c.fps), 5, 30);
  c.color = j["color"].b(c.color); c.turntable = j["turntable"].b(c.turntable); c.removeBase = j["removeBase"].b(c.removeBase);
  return c;
}
Json ScanConfig::toJson() const {
  Json j = Json::object();
  j["mode"] = mode; j["size"] = size; j["track"] = track; j["accuracy"] = accuracy; j["depthSource"] = depthSource; j["voxel"] = voxel; j["fps"] = fps;
  j["color"] = color; j["turntable"] = turntable; j["removeBase"] = removeBase;
  return j;
}
ScanProfile profileFor(const ScanConfig& c) {
  ScanProfile p;
  if (c.mode == "face") p = {"Long_range", 200, 650, 250, 480, 0.9f, 0.5f};
  else if (c.mode == "body") p = {"Long_range", 300, 1200, 400, 900, 2.0f, 1.2f};
  else if (c.size == "small") p = {"Close_range", 110, 400, 150, 300, 0.4f, 0.2f};
  else if (c.size == "large") p = {"Long_range", 250, 1200, 350, 900, 1.6f, 1.0f};
  else p = {"Long_range", 180, 750, 230, 500, 0.8f, 0.5f};
  if (c.accuracy == "fast") { p.liveVoxel *= 1.4f; p.finalVoxel *= 1.7f; }
  if (c.voxel > 0) { p.finalVoxel = std::clamp(c.voxel, 0.1f, 5.f); p.liveVoxel = std::clamp(p.finalVoxel * 1.6f, p.liveVoxel * 0.7f, 5.f); }
  return p;
}

ScannerSession::ScannerSession(std::string w) : work_(std::move(w)) {
  if (!work_.empty()) {
    std::string s = readFile(work_ + "/scanner.json");
    if (!s.empty()) try { Json j = Json::parse(s); preferred_ = j["source"].s(); mirror_ = j["mirror"].i(-1); } catch (const std::exception&) {}
  }
  prof_ = profileFor(cfg_);
  proc_ = std::thread([this] { procLoop(); });
  ctl_ = std::thread([this] { ctlLoop(); });
  storeTh_ = std::thread([this] { storeLoop(); });
}
ScannerSession::~ScannerSession() {
  { std::lock_guard<std::mutex> l(opMu_); try { stopStreams(); } catch (const std::exception&) {} }
  run_ = false;
  frCv_.notify_all(); stCv_.notify_all();
  proc_.join(); ctl_.join(); storeTh_.join();
  if (search_.joinable()) search_.join();
  if (writer_ && !kfs_.empty()) try { saveJson(false); } catch (const std::exception& e) { LOGE("scan", "%s", e.what()); }
  if (auto d = dev()) d->setRingLed(1);
}

void ScannerSession::attach(std::unique_ptr<Transport> t, DeviceDesc d, std::vector<uint8_t> raw) {
  std::lock_guard<std::mutex> l(opMu_);
  auto n = std::make_shared<Otter>(std::move(t), std::move(d));
  n->identify();
  streaming_ = false;
  std::shared_ptr<Otter> old;
  { std::lock_guard<std::mutex> q(devPtrMu_); old = std::move(dev_); dev_ = n; }
  old.reset();
  rawDesc_ = std::move(raw);
  bool wasOn = st_ == St::Scanning || st_ == St::Paused;
  {
    std::lock_guard<std::mutex> q(uiMu_);
    buttons_.clear();
  }
  n->startImu([this](const ImuSample* s, int k) { gyro_.add(s, k); },
              [this](const ButtonEvent& e) { std::lock_guard<std::mutex> q(uiMu_); buttons_[e.code] = std::max<uint32_t>(1, e.seq); });
  applyDefaults(*n);
  led_ = -1;
  if (wasOn) {
    LOGI("scan", "Scan wird nach neuer Verbindung fortgesetzt");
    startStreams();
    std::lock_guard<std::mutex> v(volMu_);
    needReloc_ = !kfs_.empty();
  } else { st_ = St::Ready; n->setRingLed(1); }
}
void ScannerSession::detach() {
  std::lock_guard<std::mutex> l(opMu_);
  try { stopStreams(); } catch (const std::exception&) {}
  std::shared_ptr<Otter> old;
  { std::lock_guard<std::mutex> q(devPtrMu_); old = std::move(dev_); }
}

void ScannerSession::applyDefaults(Otter& d) {
  // Belichtung regelt die App selbst (nachvollziehbar, sofort wirksam); Farbe überlassen wir der Kamera.
  if (d.control("irAuto")) d.setControl("irAuto", 0);
  if (d.control("colorAuto")) d.setControl("colorAuto", 1);
  if (d.control("wbAuto")) d.setControl("wbAuto", 1);
  if (auto* c = d.control("irExposure")) { int v = std::clamp(3000, c->min, c->max); d.setControl("irExposure", v); }
  if (auto* c = d.control("irGain")) d.setControl("irGain", c->min);
  irAuto_ = true;
}

Json ScannerSession::info() {
  Json j = Json::object();
  auto d = dev();
  if (!d) throw Error("Kein Scanner verbunden");
  j["model"] = d->model() ? d->model()->name : (d->version().name.empty() ? "Unbekannter 3D-Scanner" : d->version().name);
  j["verified"] = d->model() && d->model()->verified;
  j["serial"] = d->version().serial; j["firmware"] = d->version().firmware; j["hardware"] = d->version().hardware; j["pid"] = d->desc().pid;
  j["usb"] = d->usb3() ? "USB 3 (SuperSpeed)" : "USB 2 (High-Speed)";
  Json m = Json::array(); for (auto& x : d->modes()) m.push(x.name); j["modes"] = m;
  Json s = Json::array();
  for (auto& v : d->desc().vss) {
    std::string t = "Schnittstelle " + std::to_string(v.iface) + ":"; Fmt last = Fmt::Unknown;
    for (auto& f : v.modes) { if (f.fmt != last) { t += std::string(" ") + fmtName(f.fmt); last = f.fmt; } t += " " + std::to_string(f.w) + "x" + std::to_string(f.h); }
    s.push(t);
  }
  j["streams"] = s;
  Json c = Json::array();
  for (auto& x : d->controls()) {
    if (x.key == "irFlood") continue;
    Json q = Json::object();
    bool ia = x.key == "irAuto";
    q["key"] = x.key; q["label"] = ia ? "IR-Belichtung automatisch" : x.label; q["value"] = ia ? (int)irAuto_ : x.value; q["min"] = x.min; q["max"] = x.max; q["step"] = x.step; q["def"] = ia ? 1 : x.def;
    c.push(q);
  }
  if (!d->control("irAuto") && d->control("irExposure")) { Json q = Json::object(); q["key"] = "irAuto"; q["label"] = "IR-Belichtung automatisch"; q["value"] = (int)irAuto_; q["min"] = 0; q["max"] = 1; q["step"] = 1; q["def"] = 1; c.push(q); }
  j["controls"] = c;
  if (factory_.valid()) {
    Json k = Json::object();
    if (!factory_.depth.empty()) { k["baseline"] = factory_.depth[0].baseline; k["focal"] = factory_.depth[0].focal; k["dispOffset"] = factory_.depth[0].dispOffset; k["unit"] = factory_.depth[0].unit; }
    k["fx"] = rigRaw_.fx; k["cx"] = rigRaw_.cx; k["cy"] = rigRaw_.cy; k["farbe"] = rigRaw_.hasColor;
    j["calibration"] = k;
  }
  if (!work_.empty()) try {
    const Json all = Json::parse(readFile(work_ + "/calibration.json"));
    if (all.has(serial())) j["board"] = all[serial()];
  } catch (const std::exception&) {}
  j["imu"] = d->imuActive() || !d->desc().hids.empty(); j["colorOk"] = d->desc().vss.size() > 2; j["ledOk"] = d->propSupported(PropRingLed);
  return j;
}

Json ScannerSession::command(const std::string& c, const Json& a) {
  if (c == "handover") return ok();
  std::lock_guard<std::mutex> l(opMu_);
  if (c == "info") return info();
  if (c == "configure") { configure(a); return ok(); }
  if (c == "preview.start") { if (!streaming_) startStreams(); if (st_ != St::Scanning && st_ != St::Paused) st_ = St::Preview; return ok(); }
  if (c == "preview.stop") { stopStreams(); if (st_ == St::Preview || st_ == St::Starting || st_ == St::Error) st_ = St::Ready; return ok(); }
  if (c == "scan.start") { if (boardOn_) throw Error("Zuerst die Kalibrierung beenden"); scanStart(a["dir"].s()); return ok(); }
  if (c == "scan.pause") { if (st_ == St::Scanning) { st_ = St::Paused; std::lock_guard<std::mutex> v(volMu_); saveJson(false); } return ok(); }
  if (c == "scan.resume") {
    if (st_ != St::Paused) throw Error("Es ist kein pausierter Scan vorhanden");
    if (!streaming_) startStreams();
    { std::lock_guard<std::mutex> v(volMu_); needReloc_ = !kfs_.empty(); tr_ = Track::Lost; tLost_ = nowSec(); bad_ = 0; relocIdx_ = 0; }
    st_ = St::Scanning;
    return ok();
  }
  if (c == "scan.stop") return scanStop(true);
  if (c == "scan.cancel") return scanStop(false);
  if (c == "scan.rewind") { rewind(a["frames"].i(10)); return ok(); }
  if (c == "set") { setControl(a["key"].s(), a["value"].f()); return ok(); }
  if (c == "calibrate.plane") return calibratePlane();
  if (c.rfind("board.", 0) == 0) return boardCommand(c, a);
  if (c == "mirror") {
    std::string v = a["value"].s("auto");
    mirror_ = v == "on" ? 1 : v == "off" ? 0 : -1;
    Json j = Json::object(); j["source"] = preferred_; j["mirror"] = mirror_.load(); std::string s = j.dump(); if (!work_.empty()) writeFile(work_ + "/scanner.json", s.data(), s.size());
    return ok();
  }
  if (c == "diag.dump") return diagDump(a["dir"].s());
  throw Error("Unbekannter Befehl: " + c);
}

void ScannerSession::configure(const Json& a) {
  if (st_ == St::Scanning || st_ == St::Paused) throw Error("Einstellungen lassen sich erst nach dem Scan ändern");
  ScanConfig n = ScanConfig::fromJson(a, cfg_);
  ScanProfile p = profileFor(n);
  bool restart = streaming_ && (strcmp(p.range, prof_.range) || n.depthSource != cfg_.depthSource || n.fps != cfg_.fps || n.color != cfg_.color);
  cfg_ = n;
  prof_ = p;
  fallback_ = 0;
  if (restart) { stopStreams(); startStreams(); st_ = St::Preview; }
}

void ScannerSession::startStreams() {
  auto d = dev();
  if (!d || d->gone()) throw Error("Der Scanner ist nicht verbunden");
  St before = st_;
  if (before != St::Scanning && before != St::Paused) st_ = St::Starting;
  try {
    std::string src = cfg_.depthSource;
    if (before == St::Scanning || before == St::Paused) src = stereo_ ? "stereo" : "chip";
    else if (src == "auto") src = !preferred_.empty() ? preferred_ : "chip";
    std::string range = prof_.range, other = range == "Close_range" ? "Long_range" : "Close_range";
    if (src == "chip" && !d->hasMode(range, "Default")) src = "stereo";
    if (src == "stereo" && !d->hasMode(range, "Binocular") && d->hasMode(range, "Default")) src = "chip";
    const char* kind = src == "stereo" ? "Binocular" : "Default";
    if (!d->hasMode(range, kind) && d->hasMode(other, kind)) range = other;
    if (d->hasMode(range, kind)) d->selectMode(range, kind);
    else LOGW("scan", "Betriebsart %s/%s fehlt, bleibe bei %s", range.c_str(), kind, d->currentMode().c_str());
    if (d->gone()) throw Error("Der Scanner meldet sich nach dem Umschalten neu an …");
    const bool stereo_ = src == "stereo";

    // Ströme wählen
    const auto& vs = d->desc().vss;
    if (vs.empty()) throw Error("Keine Kameras gefunden");
    const bool u3 = d->usb3();
    int fps = u3 ? cfg_.fps : std::min(cfg_.fps, 15);
    StreamPlan p;
    auto pick = [&](size_t i, std::initializer_list<Fmt> f, std::initializer_list<std::pair<int, int>> sizes, int r) {
      if (i < vs.size()) for (auto& z : sizes) { auto c = UvcStream::choose(vs[i], f, z.first, z.second, r); if (c.fmt != Fmt::Unknown) return c; }
      return StreamConfig{};
    };
    if (stereo_) {
      if (u3) { p.depth = pick(0, {Fmt::Grey}, {{1280, 800}, {640, 400}}, fps); p.ir = pick(1, {Fmt::Grey}, {{1280, 800}, {640, 400}}, fps); }
      else { p.depth = pick(0, {Fmt::Grey}, {{640, 400}, {1280, 800}}, fps); p.ir = pick(1, {Fmt::Grey}, {{640, 400}, {1280, 800}}, fps); }
      if (p.depth.fmt == Fmt::Unknown || p.ir.fmt == Fmt::Unknown) throw Error("Der Scanner liefert keine Infrarotbilder für die Stereo-Berechnung");
    } else {
      if (u3) p.depth = pick(0, {Fmt::Y14, Fmt::Y10, Fmt::Y16}, {{1280, 800}, {640, 400}}, fps);
      else p.depth = pick(0, {Fmt::Y14, Fmt::Y10, Fmt::Y16}, {{640, 400}, {1280, 800}}, fps);
      if (p.depth.fmt == Fmt::Unknown) throw Error("Der Scanner bietet kein Tiefenbild an");
      p.ir = pick(1, {Fmt::Grey}, {{640, 400}, {1280, 800}}, u3 ? 15 : 5);
    }
    if (cfg_.color) p.color = pick(2, {Fmt::Mjpg}, {{1280, 720}, {1920, 1080}, {640, 360}}, u3 ? fps : 10);

    auto fc = d->readCalibration();
    if (d->gone()) throw Error("Der Scanner wurde getrennt");
    std::unique_lock<std::mutex> cl(cfgMu_);
    factory_ = std::move(fc);
    this->stereo_ = stereo_;
    rigRaw_ = buildRig(factory_, p.depth.w, p.depth.h, p.color.w, p.color.h);
    if (p.color.fmt == Fmt::Unknown) rigRaw_.hasColor = false;
    if (stereo_) {
      RigModel s = stereoRig(rigRaw_);
      rigRaw_ = s;
      int step = p.depth.w >= 1000 ? 2 : 1;
      law_ = stereoLaw(s);
      rigStore_ = s;
      if (step == 2) { rigStore_.w /= 2; rigStore_.h /= 2; rigStore_.fx /= 2; rigStore_.fy /= 2; rigStore_.cx = (s.cx - 1) / 2; rigStore_.cy = s.cy / 2; }
      liveDiv_ = 1;
      rigLive_ = rigStore_;
    } else {
      law_ = chipLaw(rigRaw_, p.depth.fmt);
      rigStore_ = rigRaw_;
      liveDiv_ = p.depth.w >= 1000 ? 2 : 1;
      rigLive_ = rigStore_.scaled(1.f / liveDiv_);
    }
    rigTrack_ = rigLive_.scaled(0.5f);
    lawBase_ = law_;
    loadCorrection();
    {
      std::lock_guard<std::mutex> l(frMu_);
      qd_.clear(); qi_.clear(); qc_.clear();
      streamGen_++;
      dropped_ = 0;
    }
    covMax_ = 0; mbBytes_ = 0; mbT_ = 0; aeExp_ = 0; aeGain_ = 0;
    cl.unlock();
    d->start(p, [this](StreamId s, FramePtr f) { onFrame(s, std::move(f)); });
    streaming_ = true;
    streamT0_ = nowSec();
    LOGI("scan", "Kameras laufen: %s, %s %dx%d@%d", d->currentMode().c_str(), fmtName(p.depth.fmt), p.depth.w, p.depth.h, d->config(StreamId::Depth).fps);
    if (before != St::Scanning && before != St::Paused) st_ = St::Preview;
    { std::lock_guard<std::mutex> l(uiMu_); error_.clear(); }
  } catch (const std::exception& e) {
    if (before != St::Scanning && before != St::Paused) { st_ = St::Error; std::lock_guard<std::mutex> l(uiMu_); error_ = e.what(); }
    LOGE("scan", "Start der Kameras fehlgeschlagen: %s", e.what());
    throw;
  }
}
void ScannerSession::stopStreams() {
  if (!streaming_) return;
  if (auto d = dev()) d->stop();
  streaming_ = false;
  std::lock_guard<std::mutex> l(frMu_);
  qd_.clear(); qi_.clear(); qc_.clear();
}

void ScannerSession::onFrame(StreamId s, FramePtr f) {
  std::lock_guard<std::mutex> l(frMu_);
  auto& q = s == StreamId::Depth ? qd_ : s == StreamId::Ir ? qi_ : qc_;
  lastRaw_[(int)s] = f;
  q.push_back(std::move(f));
  size_t cap = s == StreamId::Color ? 4 : 3;
  while (q.size() > cap) { if (s == StreamId::Depth) dropped_++; q.pop_front(); }
  if (s != StreamId::Color) frCv_.notify_one();
}

bool ScannerSession::nextBundle(Bundle& b) {
  std::unique_lock<std::mutex> l(frMu_);
  auto ready = [&] { return !run_ || (stereo_ ? !qd_.empty() && !qi_.empty() : !qd_.empty()); };
  if (!frCv_.wait_for(l, std::chrono::milliseconds(100), ready) || !run_ || !ready()) return false;
  b = {};
  if (stereo_) {
    double best = 1e9; size_t bi = 0, bj = 0;
    for (size_t i = 0; i < qd_.size(); i++) for (size_t j = 0; j < qi_.size(); j++) { double d = std::fabs(qd_[i]->t - qi_[j]->t) - 1e-4 * i; if (d < best) { best = d; bi = i; bj = j; } }
    if (best > 0.012) {   // zusammengehöriges Bild noch nicht da
      if (qd_.size() < 3 || qi_.size() < 3) { l.unlock(); usleep(1500); return false; }
      if (best > 0.03) { qd_.clear(); qi_.clear(); dropped_++; return false; }
    }
    b.depth = qd_[bi]; b.ir = qi_[bj];
    qd_.erase(qd_.begin(), qd_.begin() + bi + 1); qi_.erase(qi_.begin(), qi_.begin() + bj + 1);
  } else {
    b.depth = qd_.back();
    dropped_ += qd_.size() - 1;
    qd_.clear();
    if (!qi_.empty()) { b.ir = qi_.back(); qi_.clear(); }
  }
  double bd = 1e9;
  for (auto& c : qc_) if (std::fabs(c->t - b.depth->t) < bd) { bd = std::fabs(c->t - b.depth->t); b.color = c; }
  if (bd > 0.2) b.color.reset();
  return true;
}

void ScannerSession::procLoop() {
  setpriority(PRIO_PROCESS, 0, -8);
  double fpsT = 0; int fpsN = 0;
  while (run_) {
    Bundle b;
    if (!nextBundle(b)) { if (nowSec() - fpsT > 2) fpsTrack_ = 0; continue; }
    double t0 = nowSec();
    try { process(b); }
    catch (const std::exception& e) { LOGE("scan", "Bildverarbeitung: %s", e.what()); }
    double t1 = nowSec();
    procMs_ = procMs_ * 0.9f + (float)(t1 - t0) * 100.f;
    if (t1 - fpsT > 1) { fpsTrack_ = (float)(fpsN / (t1 - fpsT)); fpsT = t1; fpsN = 0; }
    fpsN++;
  }
}

void ScannerSession::process(Bundle& b) {
  std::lock_guard<std::mutex> cfgLock(cfgMu_);
  // Puffer wiederverwenden. Als Referenzen, damit Lambdas in parallelFor dieselben Bilder sehen.
  struct Buf { ImageU16 raw, tmp16; ImageU8 a8, b8, ir, reg, half; ImageF zl; Image<Vec2f> uv; TrackFrame tf; };
  static thread_local Buf buf;
  auto &raw = buf.raw, &tmp16 = buf.tmp16; auto &a8 = buf.a8, &b8 = buf.b8, &ir = buf.ir, &reg = buf.reg, &half = buf.half; auto& zl = buf.zl; auto& uv = buf.uv; auto& tf = buf.tf;
  const ScanProfile prof = prof_;
  const RigModel &store = rigStore_, &live = rigLive_, &track = rigTrack_;
  const DepthLaw law = law_; const int div = liveDiv_; const bool stereo = stereo_;
  if (stereo != (b.depth->fmt == Fmt::Grey)) return;     // Bild stammt noch aus der vorigen Betriebsart
  if (b.depth->w < 16) return;
  float zMax = zCut_ > 0 ? std::min(zCut_, prof.zMax) : prof.zMax;
  DepthFilter df; df.zMin = prof.zMin * 0.9f; df.zMax = zMax;
  if (stereo) {
    const int w = b.depth->w, h = b.depth->h;
    if (b.ir->w != w || b.ir->h != h || rigRaw_.w != w) return;
    flipGrey(b.depth->data.data(), w, h, a8, false);
    flipGrey(b.ir->data.data(), w, h, b8, false);
    StereoOptions o;
    o.zMin = df.zMin; o.zMax = df.zMax; o.step = w / store.w; o.iterations = 2; o.usePrior = true;
    matcher_.compute(a8, b8, rigRaw_, o, tmp16);
    bool flip = mirror_ != 1;
    if (raw.w != tmp16.w || raw.h != tmp16.h) raw = ImageU16(tmp16.w, tmp16.h);
    parallelFor(raw.h, 32, [&](size_t y) { auto* s = tmp16.row((int)y); auto* d = raw.row((int)y); if (flip) for (int x = 0; x < raw.w; x++) d[x] = s[raw.w - 1 - x]; else memcpy(d, s, raw.w * 2); });
    ir = b8;
  } else {
    decodeChipDepth(*b.depth, raw, mirror_ == 1);
    if (raw.w != store.w || raw.h != store.h) return;
    if (b.ir && b.ir->fmt == Fmt::Grey) flipGrey(b.ir->data.data(), b.ir->w, b.ir->h, ir, true); else ir = ImageU8();
  }
  if (!boardOn_) corr_.unwarp(raw, store, lawBase_);
  filterDepth(raw, law, store, df);
  downsampleDepth(raw, law, div, zl);
  if (boardOn_) boardFrame(raw, b);

  // Kennzahlen
  size_t valid = 0;
  std::vector<float> c;
  for (int y = 0; y < zl.h; y += 2) for (int x = 0; x < zl.w; x += 2) if (float z = zl.at(x, y); z > 0) { valid++; if (std::abs(x - zl.w / 2) < zl.w / 8 && std::abs(y - zl.h / 2) < zl.h / 8) c.push_back(z); }
  float cov = 4.f * valid / (zl.w * zl.h);
  if (c.size() < 20) { c.clear(); for (int y = 0; y < zl.h; y += 4) for (int x = 0; x < zl.w; x += 4) if (zl.at(x, y) > 0) c.push_back(zl.at(x, y)); }
  float cz = 0;
  if (!c.empty()) { std::nth_element(c.begin(), c.begin() + c.size() / 2, c.end()); cz = c[c.size() / 2]; }
  covMax_ = std::max(covMax_, cov);

  // Farbe
  std::vector<Vec3f> mk;
  bool haveColor = false;
  const bool wantMarkers = cfg_.track == "marker" || cfg_.track == "hybrid";
  if (b.color && store.hasColor && b.color->fmt == Fmt::Mjpg) {
    half = jpegDecode(b.color->data.data(), b.color->size, 3, 2);
    if (!half.empty()) {
      registerColor(zl, live, half, reg, wantMarkers ? &uv : nullptr);
      haveColor = true;
      if (wantMarkers) {
        ImageU8 g(half.w, half.h);
        for (size_t i = 0; i < g.px.size(); i++) g.px[i] = (uint8_t)((half.px[3 * i] * 77 + half.px[3 * i + 1] * 150 + half.px[3 * i + 2] * 29) >> 8);
        auto m2 = detectMarkers(g);
        float s = (float)store.cw / half.w;
        for (auto& m : m2) { m.u = (m.u + .5f) * s - .5f; m.v = (m.v + .5f) * s - .5f; m.r *= s; }
        mk = locateMarkers(m2, zl, live, uv);
      }
    }
  }
  {
    std::lock_guard<std::mutex> l(uiMu_);
    if (haveColor) { pvColor_ = half; pvNo_[0]++; }
    if (!ir.empty()) { pvIr_ = ir; pvNo_[1]++; }
    pvDepth_ = zl; pvNo_[2]++;
    coverage_ = cov; centerZ_ = cz; markersSeen_ = (int)mk.size();
    distState_ = cov < 0.01f ? 0 : cz < prof.optMin * 0.8f ? -2 : cz < prof.optMin ? -1 : cz > prof.optMax * 1.25f ? 2 : cz > prof.optMax ? 1 : 0;
  }
  if (!ir.empty() && nowSec() - lastAe_ > 0.25) autoExposure(ir);

  // Verfolgung
  ImageF zt;
  halveDepth(zl, zt);
  ImageU8 gt;
  if (haveColor) {
    gt = ImageU8(zt.w, zt.h);
    for (int y = 0; y < zt.h; y++) for (int x = 0; x < zt.w; x++) {
      int s = 0, n = 0;
      for (int k = 0; k < 4; k++) { const uint8_t* p = &reg.at(2 * x + (k & 1), 2 * y + (k >> 1)); if (p[0] | p[1] | p[2]) { s += (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8; n++; } }
      gt.at(x, y) = n >= 2 ? (uint8_t)std::max(1, s / n) : 0;
    }
  }
  if (st_ == St::Scanning) {
    tf.build(zt, track, haveColor ? &gt : nullptr);
    this->track(tf, zl, live, tf.n[0], haveColor ? reg : ImageU8(), mk, b.depth->t, b);
  }
  // Schlüsselbild ablegen? (track() setzt goodRun_/kfs_)
  if (st_ == St::Scanning) {
    std::lock_guard<std::mutex> l(volMu_);
    if (writer_ && tr_ == Track::Good && goodRun_ >= 2) {
      bool need = kfs_.empty();
      if (!need) {
        const Keyframe& k = kfs_.back();
        Pose r = k.pose.inverse() * pose_;
        float ang = rotAngle(r.linear()), dist = (pose_.translation() - k.pose.translation()).norm(), ref = std::max(80.f, tf.centerZ);
        double dt = b.depth->t - k.t;
        need = ang > 0.045f || dist > 0.04f * ref || (dt > 0.5 && (ang > 0.012f || dist > 0.012f * ref));
        if (spin_ > 1.2f || speed_ > 350) need = need && (ang > 0.12f || dist > 0.12f * ref);      // schnelle Bewegung: nur wenn nötig
      }
      if (need) {
        StoreItem it;
        it.k.t = b.depth->t; it.k.pose = pose_; it.k.fitness = fitness_; it.k.centerZ = tf.centerZ; it.k.markers = mk;
        it.k.sharp = 1.f / (1.f + speed_ / 60.f + spin_ / 0.25f);
        it.kf = kfs_.size();
        std::unique_lock<std::mutex> s(stMu_);
        if (store_.size() < 8) {
          it.raw = raw;
          if (b.color) it.color = b.color;
          it.gen = storeGen_;
          kfs_.push_back(it.k);
          store_.push_back(std::move(it));
          stCv_.notify_one();
        } else dropped_++;
      }
    }
  }
  // Anzeige des aktuellen Bildes
  {
    std::lock_guard<std::mutex> v(volMu_);
    Pose P = st_ == St::Scanning || st_ == St::Paused ? pose_ : Pose::Identity();
    if (st_ == St::Preview || st_ == St::Starting) { P.linear() = Vec3f(1, -1, -1).asDiagonal(); P.translation() = Vec3f(0, 0, cz > 0 ? cz : prof.optMin); }
    bool lost = tr_ == Track::Lost, preview = st_ != St::Scanning;
    std::vector<LiveVertex> pts;
    pts.reserve((size_t)zt.w * zt.h / 2);
    const Mat3f R = P.linear(); const Vec3f T = P.translation();
    if (st_ != St::Paused) for (int y = 0; y < zt.h; y++) for (int x = 0; x < zt.w; x++) {
      float z = zt.at(x, y);
      if (z <= 0) continue;
      Vec3f p = R * track.backproject((float)x, (float)y, z) + T;
      LiveVertex q{{p.x(), p.y(), p.z()}, {0, 0, 0, 0}, {0, 0, 0, 255}};
      // Einfärbung nach Abstand wie in der Originalsoftware: rot = zu nah, grün = gut, blau = zu weit
      float f = (z - prof.optMin) / (prof.optMax - prof.optMin);
      Rgba col = lost && !preview ? Rgba{235, 70, 60, 255} : f < -0.15f ? Rgba{240, 90, 60, 255} : f < 0 ? Rgba{245, 190, 60, 255} : f < 1 ? Rgba{70, 215, 120, 255} : f < 1.25f ? Rgba{70, 170, 245, 255} : Rgba{80, 100, 240, 255};
      memcpy(q.c, col.data(), 4);
      pts.push_back(q);
    }
    std::lock_guard<std::mutex> l(uiMu_);
    lv_.frame = std::move(pts); lv_.pose = P; lv_.cam = track; lv_.no++; lv_.active = true; lv_.tracked = tr_ == Track::Good || tr_ == Track::Weak;
    lv_.scanning = st_ == St::Scanning; lv_.zMin = prof.optMin; lv_.zMax = std::min(prof.optMax, zMax);
    lv_.markers.clear();
    if (wantMarkers) lv_.markers = markers_.points(1);
  }
}

Pose ScannerSession::predict(double t, std::optional<Mat3f>& rot) const {
  Pose p = pose_;
  double dt = t - tPose_, d0 = tPose_ - tPrev_;
  Mat3f dR;
  bool gyro = !cfg_.turntable && gyro_.predict(tPose_, t, dR);
  if (tPrev_ > 0 && d0 > 1e-3 && d0 < 0.3 && dt < 0.3 && goodRun_ > 1) {
    float s = (float)std::min(1.5, dt / d0);
    Pose rel = prevPose_.inverse() * pose_;
    Eigen::AngleAxisf aa(rel.linear());
    if (!gyro) dR = Eigen::AngleAxisf(aa.angle() * s * 0.85f, aa.axis()).toRotationMatrix();
    p.linear() = pose_.linear() * dR;
    p.translation() = pose_.translation() + (pose_.translation() - prevPose_.translation()) * s * 0.85f;
  } else if (gyro) p.linear() = pose_.linear() * dR;
  if (gyro) rot = p.linear();
  p.linear() = Eigen::Quaternionf(p.linear()).normalized().toRotationMatrix();
  return p;
}

void ScannerSession::track(TrackFrame& tf, const ImageF& zl, const RigModel& liveCam, const Image<Vec3f>& nrm, const ImageU8& reg, const std::vector<Vec3f>& mk, double t, const Bundle& b) {
  std::lock_guard<std::mutex> l(volMu_);
  if (!vol_ || st_ != St::Scanning) return;
  framesIn_++;
  hint_.clear();
  const bool photo = cfg_.track == "texture" || cfg_.track == "hybrid";
  const bool useMk = cfg_.track == "marker" || cfg_.track == "hybrid";
  const size_t minValid = (size_t)tf.z[0].w * tf.z[0].h / 60;
  IntegrateInput in;
  in.z = &zl; in.n = &nrm; in.cam = &liveCam; in.rgb = reg.empty() ? nullptr : &reg; in.maxWeight = cfg_.mode == "object" ? 160 : 60;

  auto integrate = [&](float w) {
    in.worldFromCam = pose_; in.weight = w;
    if (vol_->blockCount() >= 240000) warn("mem", "Speichergrenze erreicht – gröbere Auflösung oder kleineren Bereich scannen", 3);
    vol_->integrate(in, 240000);
    if (useMk) markers_.update(mk, pose_);
  };
  if (kfs_.empty() && vol_->blockCount() == 0) {       // erstes Bild legt das Koordinatensystem fest
    if (tf.valid < minValid * 2) { tr_ = Track::None; hint_ = "Kein Objekt im Messbereich"; return; }
    if (useMk && cfg_.track == "marker" && mk.size() < 3) { tr_ = Track::None; hint_ = "Mindestens 3 Marker müssen im Bild sein (" + std::to_string(mk.size()) + " erkannt)"; return; }
    pose_ = Pose::Identity();
    pose_.linear() = Vec3f(1, -1, -1).asDiagonal();     // Kamera (y unten, z vorn) -> Welt (y oben, z zum Betrachter)
    pose_.translation() = Vec3f(0, 0, tf.centerZ);
    if (cfg_.turntable) zCut_ = tf.centerZ + (cfg_.size == "small" ? 90.f : cfg_.size == "large" ? 350.f : 180.f);
    prevPose_ = lastGood_ = pose_; tPose_ = t; tPrev_ = 0; tGood_ = t;
    integrate(2);
    live_.update(*vol_, 0.9f, 1000);
    tr_ = Track::Good; goodRun_ = 2; bad_ = 0; fitness_ = 1; needReloc_ = false;
    return;
  }
  if (tf.valid < minValid) {
    bad_++; goodRun_ = 0; fitness_ = 0;
    hint_ = "Zu wenig Messpunkte – Abstand prüfen";
    if (bad_ > 4) { if (tr_ != Track::Lost) tLost_ = t; tr_ = Track::Lost; } else tr_ = Track::Weak;
    return;
  }
  TrackResult r;
  bool good = false;
  const float zref = std::max(120.f, tf.centerZ), rmseMax = std::max(0.9f, 0.0035f * zref) + vol_->voxel() * 0.3f;
  if (tr_ != Track::Lost && !needReloc_) {
    TrackOptions o;
    o.photometric = photo;
    o.maxDist = std::max(5.f, 0.025f * zref);
    Pose p = predict(t, o.rotPrior);
    if (useMk) for (auto& m : mk) { int i = markers_.match(p * m, 12); if (i >= 0) o.markers.push_back({m, markers_.m[i].p}); }
    vol_->raycast(tf.cam[0], p, prof_.zMin * 0.8f, prof_.zMax * 1.1f, mv_);
    r = trackFrame(tf, mv_, p, o);
    good = r.converged && r.fitness > 0.55f && r.overlap > 0.18f && r.rmse < rmseMax;
    if (good) {
      Pose d = pose_.inverse() * r.pose;
      double dt = std::max(0.01, t - tPose_);
      float ang = rotAngle(d.linear()), dist = (r.pose * Vec3f(0, 0, zref) - pose_ * Vec3f(0, 0, zref)).norm();
      if (ang > 0.12f + 3.0f * dt || dist > 12 + 900 * dt) { good = false; hint_ = "Zu schnell bewegt"; }
    }
    if (cfg_.track == "marker" && good && o.markers.size() < 3) hint_ = "Weniger als 3 bekannte Marker im Bild";
  } else {
    good = relocalise(tf, mk, t, r);
    if (good) { LOGI("scan", "Position wiedergefunden (Fitness %.2f, Überlappung %.2f)", r.fitness, r.overlap); goodRun_ = 0; needReloc_ = false; tPrev_ = 0; }
  }
  if (good) {
    double dt = std::max(0.01, t - tPose_);
    bool cont = tr_ != Track::Lost && goodRun_ > 0;
    Mat3f dR = pose_.linear().transpose() * r.pose.linear();
    if (cont) {
      speed_ = 0.7f * speed_ + 0.3f * (float)((r.pose.translation() - pose_.translation()).norm() / dt);
      spin_ = 0.7f * spin_ + 0.3f * (float)(rotAngle(dR) / dt);
      if (!cfg_.turntable && r.fitness > 0.8f && r.weakest > 0.015f) {
        gyro_.learn(dR, tPose_, t);
        if (gyro_.mirrored()) warn("mirror", "Tiefenbild scheint gespiegelt zu sein – in der Diagnose „Spiegelung“ umschalten", 20);
      }
    } else speed_ = spin_ = 0;
    prevPose_ = pose_; tPrev_ = cont ? tPose_ : 0;
    pose_ = r.pose; tPose_ = t; lastGood_ = pose_; tGood_ = t;
    fitness_ = r.fitness; weakest_ = r.weakest;
    goodRun_++; bad_ = 0;
    bool weak = r.fitness < 0.72f || r.overlap < 0.35f || (r.weakest < 0.0015f && !photo && !useMk);
    tr_ = weak ? Track::Weak : Track::Good;
    if (weak && hint_.empty()) hint_ = r.weakest < 0.0015f && r.fitness > 0.72f ? "Form zu eben oder rund: mehr Umgebung ins Bild nehmen, Marker kleben oder Verfolgung „Textur“ wählen"
                                      : r.overlap < 0.35f ? "Zu viel Neues auf einmal – langsamer bewegen" : "Erfassung unsicher – langsamer bewegen";
    else if (spin_ > 1.0f || speed_ > 300) hint_ = "Etwas langsamer bewegen";
    // Gute Bilder ins Modell übernehmen; nach einem Verlust erst zwei Bilder bestätigen lassen
    if (goodRun_ >= 2 && !(r.weakest < 0.0006f && !photo && !useMk && r.fitness < 0.9f)) integrate(weak ? 0.4f : 1.f);
    if (goodRun_ == 1) tr_ = Track::Weak;
  } else {
    bad_++; fitness_ = r.converged ? r.fitness : 0;
    if (tr_ != Track::Lost) { tr_ = Track::Weak; if (bad_ > 4) { tr_ = Track::Lost; tLost_ = t; relocIdx_ = 0; LOGW("scan", "Position verloren (Fitness %.2f, Überlappung %.2f, RMS %.2f)", r.fitness, r.overlap, r.rmse); } }
    goodRun_ = 0;
    if (hint_.empty()) hint_ = tr_ == Track::Lost ? "Zurück zu einer bereits gescannten Stelle" : "Langsamer bewegen";
  }
  // Live-Netz: so viele Kacheln, wie die Zeit erlaubt
  double now = nowSec();
  if (tr_ != Track::Lost && now - lastMesh_ > 0.066) { live_.update(*vol_, 1.6f, procMs_ < 30 ? 48 : 20); lastMesh_ = nowSec(); }
}

bool ScannerSession::relocalise(const TrackFrame& tf, const std::vector<Vec3f>& mk, double t, TrackResult& out) {
  const float zref = std::max(120.f, tf.centerZ);
  std::vector<Pose> cand;
  // 1) Marker, 2) Ergebnis der Hintergrundsuche, 3) letzte Lage (mit Kreiselsensor nachgeführt), 4) Schlüsselbilder reihum
  if (mk.size() >= 3) { auto r = registerMarkers(mk, markers_.points(2), 2.0f); if (r.ok) cand.push_back(r.T); }
  { std::lock_guard<std::mutex> l(foundMu_); if (found_) { cand.push_back(*found_); found_.reset(); } }
  Pose base = lastGood_;
  Mat3f dR;
  bool gyro = !cfg_.turntable && gyro_.predict(tGood_, t, dR);
  if (gyro) base.linear() = lastGood_.linear() * dR;
  if (relocIdx_ % 2 == 0) cand.push_back(base);
  int n = (int)kfs_.size();
  if (n) {
    // Mit Kreiselsensor: Schlüsselbilder mit ähnlicher Blickrichtung zuerst
    std::vector<std::pair<float, int>> order;
    for (int i = 0; i < n; i++) order.push_back({gyro ? rotAngle(base.linear().transpose() * kfs_[i].pose.linear()) + 1e-4f * (n - i) : (float)(n - i), i});
    std::sort(order.begin(), order.end());
    int lim = gyro ? std::min(n, 24) : n;
    for (int k = 0; k < 2; k++) { const Keyframe& q = kfs_[order[(relocIdx_ * 2 + k) % lim].second]; Pose p = q.pose; if (gyro) p.linear() = base.linear(); cand.push_back(p); }
  }
  relocIdx_++;
  TrackResult best;
  float bs = 0;
  for (auto& p : cand) {
    vol_->raycast(tf.cam[0], p, prof_.zMin * 0.8f, prof_.zMax * 1.1f, mv_);
    if (mv_.hits < 400) continue;
    TrackOptions o;
    o.maxDist = 0.06f * zref; o.coarseIterations = 14;
    TrackResult r = trackFrame(tf, mv_, p, o);
    if (!r.converged || r.overlap < 0.25f) continue;
    // zweite Runde mit neuem Raycast von der gefundenen Lage: nur echte Treffer bleiben gut
    vol_->raycast(tf.cam[0], r.pose, prof_.zMin * 0.8f, prof_.zMax * 1.1f, mv_);
    o.maxDist = 0.02f * zref; o.coarseIterations = 5;
    r = trackFrame(tf, mv_, r.pose, o);
    float s = r.fitness * std::min(1.f, r.overlap / 0.6f);
    if (r.converged && r.fitness > 0.78f && r.overlap > 0.45f && r.rmse < std::max(0.7f, 0.003f * zref) + vol_->voxel() * 0.3f && s > bs) { bs = s; best = r; }
    if (bs > 0.85f) break;
  }
  if (bs > 0) { out = best; return true; }
  if (t - tLost_ > 2.0 && !searching_ && nowSec() - lastSearch_ > 3) startGlobalSearch(tf);
  return false;
}

void ScannerSession::startGlobalSearch(const TrackFrame& tf) {
  if (search_.joinable()) search_.join();
  auto src = std::make_shared<PointCloud>();
  const ImageF& z = tf.z[1];
  for (int y = 0; y < z.h; y++) for (int x = 0; x < z.w; x++) if (z.at(x, y) > 0 && tf.n[1].at(x, y).squaredNorm() > .5f) { src->P.push_back(tf.cam[1].backproject((float)x, (float)y, z.at(x, y))); src->N.push_back(tf.n[1].at(x, y)); }
  auto dst = std::make_shared<PointCloud>(vol_->extractPoints(2, false));
  if (src->size() < 800 || dst->size() < 2000) return;
  searching_ = true;
  lastSearch_ = nowSec();
  const float voxel = vol_->voxel();
  search_ = std::thread([this, src, dst, voxel] {
    setpriority(PRIO_PROCESS, 0, 5);
    try {
      voxelDownsample(*dst, std::max(1.f, voxel * 2));
      RegResult r = registerGlobal(*src, *dst, [this](float, const char*) { return run_ && tr_ == Track::Lost; });
      if (r.ok) { std::lock_guard<std::mutex> l(foundMu_); found_ = r.T; }
      LOGI("scan", "Globale Suche: %s (Fitness %.2f)", r.ok ? "Kandidat" : "nichts gefunden", r.fitness);
    } catch (const std::exception&) {}
    searching_ = false;
  });
}

// ---- Scan-Ablauf --------------------------------------------------------------------------------
void ScannerSession::scanStart(const std::string& dir) {
  if (st_ == St::Scanning || st_ == St::Paused) throw Error("Es läuft bereits ein Scan");
  if (dir.empty()) throw Error("Kein Speicherort angegeben");
  if (!streaming_) startStreams();
  auto w = std::make_unique<ScanWriter>(dir);
  std::lock_guard<std::mutex> v(volMu_);
  { std::lock_guard<std::mutex> s(stMu_); store_.clear(); storeGen_++; storeError_.clear(); }
  writer_ = std::move(w);
  scanDir_ = dir;
  vol_ = std::make_unique<TsdfVolume>(prof_.liveVoxel, std::max(prof_.liveVoxel * 4, stereo_ ? 1.6f : 1.4f));
  live_.clear();
  kfs_.clear(); markers_.m.clear();
  tr_ = Track::None; bad_ = goodRun_ = 0; framesIn_ = 0; needReloc_ = false; zCut_ = 0; fitness_ = 0; speed_ = spin_ = 0; tPrev_ = 0;
  { std::lock_guard<std::mutex> l(foundMu_); found_.reset(); }
  saveJson(false);
  st_ = St::Scanning;
  LOGI("scan", "Scan gestartet (%s, %s, Voxel %.2f mm)", cfg_.mode.c_str(), cfg_.track.c_str(), prof_.liveVoxel);
}
void ScannerSession::saveJson(bool complete) {
  if (!writer_) return;
  Json m = Json::object();
  m["version"] = 1; m["complete"] = complete; m["settings"] = cfg_.toJson(); m["source"] = stereo_ ? "stereo" : "chip";
  m["zMin"] = prof_.zMin; m["zMax"] = zCut_ > 0 ? std::min(zCut_, prof_.zMax) : prof_.zMax; m["voxel"] = prof_.finalVoxel; m["liveVoxel"] = prof_.liveVoxel;
  if (auto d = dev()) { m["scanner"] = d->model() ? d->model()->name : ""; m["mode"] = d->currentMode(); }
  RigModel r = rigStore_;
  r.mirrored = mirror_ == 1;
  std::vector<Keyframe> k;
  { std::lock_guard<std::mutex> s(stMu_); for (auto& f : kfs_) if (f.bytes) k.push_back(f); }
  writer_->flush();
  writeScanJson(scanDir_, m, r, law_, k);
  lastSave_ = nowSec();
}
Json ScannerSession::scanStop(bool keep) {
  if (st_ != St::Scanning && st_ != St::Paused) { if (keep) throw Error("Es läuft kein Scan"); return ok(); }
  st_ = St::Paused;
  if (search_.joinable()) { { std::lock_guard<std::mutex> v(volMu_); tr_ = Track::None; } search_.join(); }
  if (keep) { std::unique_lock<std::mutex> s(stMu_); stCv_.wait_for(s, std::chrono::seconds(20), [&] { return (store_.empty() && !storing_) || !storeError_.empty(); }); }
  std::lock_guard<std::mutex> v(volMu_);
  Json r = Json::object();
  std::string err;
  if (keep) {
    try {
      saveJson(true);
      PointCloud pc = vol_->extractPoints(1.5f, rigStore_.hasColor);
      if (pc.size() > 400000) voxelDownsample(pc, prof_.liveVoxel * std::sqrt(pc.size() / 300000.f));
      if (!pc.empty()) savePointCloud(scanDir_ + "/preview.ply", pc);
      r["points"] = pc.size();
    } catch (const std::exception& e) { err = e.what(); }
    r["keyframes"] = kfs_.size(); r["frames"] = framesIn_;
    LOGI("scan", "Scan beendet: %zu Schlüsselbilder aus %llu Bildern, %.1f MB", kfs_.size(), (unsigned long long)framesIn_, writer_->size() / 1e6);
  } else {
    { std::lock_guard<std::mutex> s(stMu_); store_.clear(); storeGen_++; }
    std::string d = scanDir_;
    for (const char* f : {"/frames.bin", "/scan.json", "/scan.json.tmp", "/preview.ply"}) unlink((d + f).c_str());
    live_.clear();
  }
  { std::lock_guard<std::mutex> s(stMu_); writer_.reset(); }
  vol_.reset();
  zCut_ = 0;
  tr_ = Track::None;
  st_ = streaming_ ? St::Preview : St::Ready;
  if (!err.empty()) throw Error(err);
  return r;
}
void ScannerSession::rewind(int n) {
  if (st_ != St::Scanning && st_ != St::Paused) throw Error("Es läuft kein Scan");
  { std::unique_lock<std::mutex> s(stMu_); stCv_.wait_for(s, std::chrono::seconds(8), [&] { return store_.empty() && !storing_; }); }
  std::lock_guard<std::mutex> v(volMu_);
  if (kfs_.empty()) return;
  n = std::clamp(n, 1, (int)kfs_.size());
  size_t keep = kfs_.size() - n;
  {
    std::lock_guard<std::mutex> s(stMu_);
    writer_->truncate(keep ? kfs_[keep].offset : 0);
    kfs_.resize(keep);
  }
  writer_->flush();
  float voxel = vol_->voxel(), trunc = vol_->trunc();
  vol_ = std::make_unique<TsdfVolume>(voxel, trunc);
  live_.clear();
  markers_.m.clear();
  bad_ = goodRun_ = 0; tPrev_ = 0;
  if (!keep) { tr_ = Track::None; needReloc_ = false; saveJson(false); return; }
  ScanReader rd(scanDir_ + "/frames.bin", 0);
  const bool useMk = cfg_.track == "marker" || cfg_.track == "hybrid";
  FrameData fd; ImageF zl, zt; Image<Vec3f> nr; ImageU8 reg;
  for (auto& k : kfs_) {
    if (!rd.read(k, fd)) continue;
    downsampleDepth(fd.raw, law_, liveDiv_, zl);
    halveDepth(zl, zt); depthNormals(zt, rigTrack_, nr);
    IntegrateInput in; in.z = &zl; in.n = &nr; in.cam = &rigLive_; in.worldFromCam = k.pose; in.weight = 4; in.maxWeight = 160;
    ImageU8 h;
    if (!fd.jpeg.empty() && rigLive_.hasColor && !(h = jpegDecode(fd.jpeg.data(), fd.jpeg.size(), 3, 2)).empty()) { registerColor(zl, rigLive_, h, reg); in.rgb = &reg; }
    vol_->integrate(in, 240000);
    if (useMk) markers_.update(k.markers, k.pose);
  }
  live_.update(*vol_, 1.6f, 100000);
  pose_ = prevPose_ = lastGood_ = kfs_.back().pose; tPose_ = tGood_ = kfs_.back().t;
  needReloc_ = true; tr_ = Track::Lost; tLost_ = nowSec(); relocIdx_ = 0;
  saveJson(false);
  LOGI("scan", "%d Schlüsselbilder zurückgenommen, %zu verbleiben", n, keep);
}

void ScannerSession::storeLoop() {
  setpriority(PRIO_PROCESS, 0, 2);
  while (run_) {
    StoreItem it;
    {
      std::unique_lock<std::mutex> s(stMu_);
      stCv_.wait_for(s, std::chrono::milliseconds(300), [&] { return !run_ || !store_.empty(); });
      if (store_.empty()) continue;
      it = std::move(store_.front());
      store_.pop_front();
      storing_ = true;
    }
    std::string err;
    std::vector<uint8_t> jpg, packed = packDepth(it.raw);
    if (it.color) jpg.assign(it.color->data.begin(), it.color->data.begin() + it.color->size);
    {
      std::lock_guard<std::mutex> s(stMu_);
      if (writer_ && it.gen == storeGen_) try { writer_->write(it.k, packed, jpg); if (it.kf < kfs_.size()) { kfs_[it.kf].offset = it.k.offset; kfs_[it.kf].bytes = it.k.bytes; } }
      catch (const std::exception& e) { err = e.what(); storeError_ = err; LOGE("scan", "%s", e.what()); }
      storing_ = false;
    }
    stCv_.notify_all();
    if (!err.empty()) warn("store", err, 10);
  }
}

// ---- Belichtung, LED, automatische Quellenwahl ---------------------------------------------------
void ScannerSession::autoExposure(const ImageU8& g) {
  lastAe_ = nowSec();
  int hist[256] = {}, n = 0; long sum = 0;
  for (int y = g.h / 6; y < g.h * 5 / 6; y += 3) for (int x = g.w / 6; x < g.w * 5 / 6; x += 3) { int v = g.at(x, y); hist[v]++; sum += v; n++; }
  if (!n) return;
  int c = 0, p = 255;
  while (p > 0 && (c += hist[p]) < n / 50) p--;
  irP98_ = (float)p; irMean_ = (float)sum / n;
  if (!irAuto_) return;
  auto d = dev();
  if (!d) return;
  Control *e = d->control("irExposure"), *k = d->control("irGain");
  if (!e) return;
  float f = 1;
  if (p >= 250) f = hist[255] + hist[254] + hist[253] > n / 20 ? 0.6f : 0.8f;
  else if (p > 225) f = 0.92f;
  else if (p < 90) f = 1.6f;
  else if (p < 165) f = std::min(1.35f, 195.f / p);
  if (f == 1) return;
  // Zuerst Belichtungszeit bis zur Bewegungsunschärfe-Grenze, danach Verstärkung
  int eMax = std::min(e->max, cfg_.turntable ? 12000 : 7000), ne = e->value, ng = k ? k->value : 0;
  int gMax = k ? k->min + (k->max - k->min) * 6 / 10 : 0;
  if (f > 1) { if (ne < eMax) ne = std::min(eMax, std::max(ne + e->step, (int)(ne * f))); else if (k && ng < gMax) ng = std::min(gMax, std::max(ng + k->step, (int)(ng * f))); }
  else { if (k && ng > k->min) ng = std::max(k->min, std::min(ng - k->step, (int)(ng * f))); else ne = std::max(e->min, std::min(ne - e->step, (int)(ne * f))); }
  if (ne != e->value) aeExp_ = ne;
  if (k && ng != k->value) aeGain_ = ng;
}
void ScannerSession::setControl(const std::string& key, float v) {
  auto d = dev();
  if (!d) throw Error("Kein Scanner verbunden");
  int i = (int)std::lround(v);
  if (key == "irAuto") { irAuto_ = i != 0; return; }
  if (key == "led") { d->setRingLed(i); led_ = i; return; }
  if (key == "irExposure" || key == "irGain") irAuto_ = false;
  if (key == "colorExposure" || key == "colorGain") if (auto* c = d->control("colorAuto"); c && c->value) d->setControl("colorAuto", 0);
  if (key == "wb") if (auto* c = d->control("wbAuto"); c && c->value) d->setControl("wbAuto", 0);
  if (!d->control(key)) throw Error("Diese Einstellung unterstützt der Scanner nicht");
  if (!d->setControl(key, i)) throw Error("Der Scanner hat die Einstellung abgelehnt");
}
void ScannerSession::warn(const std::string& k, const std::string& t, double s) { std::lock_guard<std::mutex> l(uiMu_); warn_[k] = {t, nowSec() + s}; }

void ScannerSession::ctlLoop() {
  int led = -2; double ledT = 0;
  while (run_) {
    usleep(60000);
    auto d = dev();
    if (!d || d->gone()) { led = -2; continue; }
    double now = nowSec();
    if (int e = aeExp_.exchange(0)) d->setControl("irExposure", e);
    if (int g = aeGain_.exchange(0)) d->setControl("irGain", g);
    // Ringlicht zeigt den Zustand am Scanner selbst an
    St s = st_;
    int want = 1;
    if (s == St::Scanning) want = tr_ == Track::Good ? 3 : tr_ == Track::Lost ? 6 : tr_ == Track::Weak ? 4 : 2;
    else if (s == St::Paused) want = 2;
    else if (s == St::Error) want = 6;
    if (want != led && now - ledT > 0.35) { d->setRingLed(want); led = want; ledT = now; }
    // liefert die gewählte Tiefenquelle nichts, auf die andere umschalten (nur in der Vorschau, nur bei „auto“)
    if (s == St::Preview && streaming_ && cfg_.depthSource == "auto" && fallback_ < 2) {
      double run = now - streamT0_;
      auto ds = d->stats(StreamId::Depth);
      bool noFrames = run > 3.5 && ds.frames == 0;
      bool noDepth = run > 6 && covMax_ < 0.004f && irP98_ > 70 && irMean_ > 4;
      if (noFrames || noDepth) {
        std::unique_lock<std::mutex> l(opMu_, std::try_to_lock);
        if (l.owns_lock() && st_ == St::Preview && streaming_) {
          fallback_++;
          std::string other = stereo_ ? "chip" : "stereo";
          LOGW("scan", "Tiefenquelle %s liefert %s – wechsle zu %s", stereo_ ? "stereo" : "chip", noFrames ? "keine Bilder" : "keine Tiefe", other.c_str());
          preferred_ = other;
          try { stopStreams(); startStreams(); } catch (const std::exception& e) { LOGE("scan", "%s", e.what()); }
        }
      }
    }
    if (s == St::Preview && streaming_ && covMax_ > 0.05f && cfg_.depthSource == "auto") {
      std::string cur = stereo_ ? "stereo" : "chip";
      static thread_local std::string saved;
      if (saved != cur && !work_.empty()) {
        std::unique_lock<std::mutex> l(opMu_, std::try_to_lock);
        if (l.owns_lock()) { saved = preferred_ = cur; Json j = Json::object(); j["source"] = cur; j["mirror"] = mirror_.load(); std::string q = j.dump(); writeFile(work_ + "/scanner.json", q.data(), q.size()); }
      }
    }
    // Sicherung während langer Scans
    if (s == St::Scanning && now - lastSave_ > 15) { std::unique_lock<std::mutex> v(volMu_, std::try_to_lock); if (v.owns_lock()) try { saveJson(false); } catch (const std::exception& e) { v.unlock(); warn("store", e.what(), 10); lastSave_ = now; } }
    // Datenrate
    if (now - mbT_ > 1) {
      uint64_t by = 0;
      for (int i = 0; i < 3; i++) by += d->stats((StreamId)i).bytes;
      mbps_ = mbT_ > 0 && by >= mbBytes_ ? (float)((by - mbBytes_) / (now - mbT_) / 1e6) : 0;
      mbBytes_ = by; mbT_ = now;
      if (streaming_ && !d->usb3()) warn("usb2", "Nur USB-2-Verbindung – für volle Bildrate ein USB-3-Kabel bzw. einen USB-3-Hub verwenden", 5);
    }
  }
}

// ---- Status / Vorschau ----------------------------------------------------------------------------
Json ScannerSession::status() {
  Json j = Json::object();
  auto d = dev();
  St s = st_;
  bool gone = d && d->gone();
  const char* names[] = {"connecting", "ready", "starting", "preview", "scanning", "paused", "error"};
  j["state"] = gone ? "lost" : names[(int)s];
  std::lock_guard<std::mutex> l(uiMu_);
  if (!error_.empty() && s == St::Error) j["error"] = error_;
  j["model"] = d && d->model() ? d->model()->name : "";
  uint64_t bad = 0;
  if (d && streaming_) {
    auto a = d->stats(StreamId::Depth), b = d->stats(StreamId::Ir), c = d->stats(StreamId::Color);
    j["fpsDepth"] = a.fps; j["fpsIr"] = b.fps; j["fpsColor"] = c.fps;
    bad = a.bad + b.bad + c.bad + a.urbErrors + b.urbErrors + c.urbErrors;
  }
  j["fpsTrack"] = streaming_ ? fpsTrack_ : 0.f; j["procMs"] = procMs_; j["dropped"] = dropped_; j["mbps"] = mbps_;
  j["distance"] = centerZ_; j["distanceState"] = distState_; j["rangeMin"] = prof_.optMin; j["rangeMax"] = prof_.optMax;
  static const char* tn[] = {"none", "good", "weak", "lost"};
  j["tracking"] = tn[(int)tr_.load()]; j["fitness"] = fitness_;
  j["voxel"] = prof_.liveVoxel; j["finalVoxel"] = prof_.finalVoxel; j["markers"] = markersSeen_; j["coverage"] = coverage_;
  j["depthSource"] = stereo_ ? "stereo" : "chip"; j["mode"] = d ? d->currentMode() : ""; j["imu"] = d && d->imuActive(); j["gyro"] = gyro_.ready();
  if (d) { if (auto* c = d->control("irExposure")) j["irExposure"] = c->value; if (auto* c = d->control("irGain")) j["irGain"] = c->value; }
  Json b = Json::array();
  for (auto& x : buttons_) { Json q = Json::object(); q["code"] = x.first; q["seq"] = (int64_t)x.second; b.push(q); }
  j["buttons"] = b;
  j["triangles"] = live_.triangles(); j["points"] = live_.triangles() / 2;
  BBox bb = live_.bounds();
  j["size"] = Json::vec(bb.size(), 3);
  j["usbErrors"] = bad + (d ? d->xuErrors() : 0);
  double now = nowSec();
  Json w = Json::array();
  for (auto it = warn_.begin(); it != warn_.end();) { if (it->second.second < now) it = warn_.erase(it); else { w.push(it->second.first); ++it; } }
  j["warnings"] = w;
  // Werte unter volMu_ nur, wenn gerade frei (die Verarbeitung soll nie warten)
  static thread_local size_t kf = 0; static thread_local uint64_t fr = 0; static thread_local double mem = 0; static thread_local std::string hint;
  std::unique_lock<std::mutex> v(volMu_, std::try_to_lock);
  if (v.owns_lock()) { kf = kfs_.size(); fr = framesIn_; mem = vol_ ? vol_->memoryBytes() / 1e6 : 0; hint = hint_; }
  j["keyframes"] = kf; j["frames"] = fr; j["memoryMb"] = mem;
  if (!hint.empty() && s == St::Scanning) j["trackHint"] = hint;
  return j;
}

int ScannerSession::preview(int kind, uint32_t* out, int w, int h, int stride) {
  if (kind < 0 || kind > 2 || w < 2 || h < 2) return -1;
  std::lock_guard<std::mutex> l(uiMu_);
  int no = pvNo_[kind];
  if (!no) return -1;
  auto rgba = [](int r, int g, int b) { return 0xff000000u | (uint32_t)b << 16 | (uint32_t)g << 8 | (uint32_t)r; };   // Speicherfolge R,G,B,A
  int iw = kind == 0 ? pvColor_.w : kind == 1 ? pvIr_.w : pvDepth_.w, ih = kind == 0 ? pvColor_.h : kind == 1 ? pvIr_.h : pvDepth_.h;
  if (iw < 2) return -1;
  // seitenrichtig einpassen (Ränder schwarz)
  float s = std::max((float)iw / w, (float)ih / h), ox = (iw - w * s) / 2, oy = (ih - h * s) / 2;
  float z0 = prof_.optMin * 0.8f, z1 = prof_.optMax * 1.15f;
  for (int y = 0; y < h; y++) {
    uint32_t* o = out + (size_t)y * stride;
    int sy = (int)((y + .5f) * s + oy);
    for (int x = 0; x < w; x++) {
      int sx = (int)((x + .5f) * s + ox);
      if (sx < 0 || sy < 0 || sx >= iw || sy >= ih) { o[x] = 0xff000000u; continue; }
      if (kind == 0) { const uint8_t* p = &pvColor_.at(sx, sy); o[x] = rgba(p[0], p[1], p[2]); }
      else if (kind == 1) { int v = pvIr_.at(sx, sy); o[x] = rgba(v, v, v); }
      else {
        float z = pvDepth_.at(sx, sy);
        if (z <= 0) { o[x] = 0xff000000u; continue; }
        // nah = rot über gelb/grün bis blau = fern
        float t = std::clamp((z - z0) / (z1 - z0), 0.f, 1.f) * 4;
        auto ch = [&](float c) { return (int)(255 * std::clamp(1.5f - std::fabs(t - c), 0.f, 1.f)); };
        o[x] = rgba(ch(0.5f), ch(1.8f), ch(3.4f));
      }
    }
  }
  return no;
}
bool ScannerSession::liveView(LiveView& v, uint64_t since) {
  std::lock_guard<std::mutex> l(uiMu_);
  if (lv_.no == since) return false;
  v = lv_;
  v.active = streaming_;
  return true;
}

// ---- Diagnose -------------------------------------------------------------------------------------
Json ScannerSession::calibratePlane() {
  if (!streaming_) throw Error("Bitte zuerst die Vorschau starten");
  ImageF z; RigModel m;
  { std::lock_guard<std::mutex> l(uiMu_); z = pvDepth_; }
  m = rigLive_;
  std::vector<Vec3f> P;
  for (int y = z.h / 4; y < z.h * 3 / 4; y += 2) for (int x = z.w / 4; x < z.w * 3 / 4; x += 2) if (z.at(x, y) > 0) P.push_back(m.backproject((float)x, (float)y, z.at(x, y)));
  if (P.size() < 2000) throw Error("Keine ebene Fläche im Bild. Scanner frontal auf eine helle, matte Wand oder Platte richten.");
  Vec3f c, n; std::vector<uint8_t> use(P.size(), 1); float rms = 0; size_t k = 0;
  for (int it = 0; it < 6; it++) {
    Vec3d s = Vec3d::Zero(); k = 0;
    for (size_t i = 0; i < P.size(); i++) if (use[i]) { s += P[i].cast<double>(); k++; }
    if (k < 1000) throw Error("Keine ebene Fläche erkannt");
    s /= (double)k; Mat3d C = Mat3d::Zero();
    for (size_t i = 0; i < P.size(); i++) if (use[i]) { Vec3d q = P[i].cast<double>() - s; C += q * q.transpose(); }
    Eigen::SelfAdjointEigenSolver<Mat3d> es(C);
    n = es.eigenvectors().col(0).cast<float>(); c = s.cast<float>(); rms = (float)std::sqrt(std::max(0., es.eigenvalues()[0]) / k);
    for (size_t i = 0; i < P.size(); i++) use[i] = std::fabs(n.dot(P[i] - c)) < std::max(0.3f, 3 * rms);
  }
  if (k < P.size() * 0.6) throw Error("Die Fläche ist nicht eben genug");
  Json j = Json::object();
  j["rms"] = rms; j["distance"] = std::fabs(n.dot(c)); j["points"] = k; j["tilt"] = std::acos(std::min(1.f, std::fabs(n.z()))) * 57.29578f;
  float expect = 0.05f + 0.0006f * std::fabs(n.dot(c));
  j["scaleHint"] = rms < expect ? "Messung in Ordnung" : rms < 3 * expect ? "Erhöhtes Rauschen – Belichtung und Abstand prüfen" : "Starke Abweichung – Fläche, Abstand und Tiefenquelle prüfen";
  return j;
}

// ---- Kalibrierung mit der Punkteplatte -----------------------------------------------------------------
namespace {
struct BoardStep { float dist; int dir; const char* text; };    // dir: 0 gerade, 1 rechts, 2 links, 3 oben, 4 unten näher
constexpr BoardStep kSteps[] = {
  {200, 0, "Gerade auf die Platte schauen, Abstand 20 cm"}, {250, 0, "Etwas weiter weg: Abstand 25 cm"},
  {320, 0, "Noch weiter weg: Abstand 32 cm"}, {390, 0, "Grösster Abstand: 39 cm"},
  {290, 1, "Schräg halten: Die rechte Seite der Platte kommt näher"}, {290, 2, "Schräg halten: Die linke Seite der Platte kommt näher"},
  {290, 3, "Schräg halten: Die obere Seite der Platte kommt näher"}, {290, 4, "Schräg halten: Die untere Seite der Platte kommt näher"}};
constexpr int kNeed = 3;
constexpr size_t kStepCount = sizeof kSteps / sizeof *kSteps;
Json boardJson(const BoardResult& r) {
  Json j = Json::object();
  j["ok"] = r.ok; j["absolute"] = r.absolute; j["message"] = r.message; j["views"] = r.views;
  j["pitchMeasured"] = r.pitchMeasured; j["pitch"] = r.pitch; j["flatBefore"] = r.flatBefore; j["flatAfter"] = r.flatAfter;
  j["scaleBefore"] = r.scaleBefore; j["scaleAfter"] = r.scaleAfter; j["maxAfter"] = r.maxAfter; j["zMin"] = r.zMin; j["zMax"] = r.zMax;
  return j;
}
}  // namespace
std::string ScannerSession::serial() const { auto d = dev(); std::string s = d ? d->version().serial : ""; return s.empty() ? "unbekannt" : s; }
void ScannerSession::loadCorrection() {
  corr_ = {}; law_ = lawBase_;
  if (boardOn_ || work_.empty()) return;
  std::string s = readFile(work_ + "/calibration.json");
  if (s.empty()) return;
  try {
    const Json j = Json::parse(s)[serial()][stereo_ ? "stereo" : "chip"];
    if (j.isNull()) return;
    DepthCorrection c; c.k = j["k"].d(1); c.e = j["e"].d(); for (int i = 0; i < 3; i++) c.q[i] = j["q"][i].d();
    if (!(c.k > 0.7 && c.k < 1.3) || std::fabs(c.e) > 2e-3) throw Error("Werte ausserhalb des Bereichs");
    corr_ = c; law_ = c.apply(lawBase_);
    LOGI("scan", "Eigene Kalibrierung aktiv: Massstab %.5f, Versatz %.3g /mm", c.k, c.e);
  } catch (const std::exception& e) { LOGW("scan", "Eigene Kalibrierung unlesbar, Werkswerte gelten: %s", e.what()); }
}
Json ScannerSession::boardCommand(const std::string& c, const Json& a) {
  if (st_ == St::Scanning || st_ == St::Paused) throw Error("Während eines Scans ist keine Kalibrierung möglich");
  if (c == "board.start") {
    configure(Json::parse(R"({"mode":"object","size":"medium","track":"geometry","color":true})"));
    { std::lock_guard<std::mutex> l(boardMu_); board_ = {}; }
    boardOn_ = true;
    try { if (!streaming_) startStreams(); else { std::lock_guard<std::mutex> l(cfgMu_); loadCorrection(); } } catch (...) { boardOn_ = false; throw; }
    if (!rigRaw_.hasColor) { boardOn_ = false; std::lock_guard<std::mutex> l(cfgMu_); loadCorrection(); throw Error("Die Kalibrierung braucht die Farbkamera"); }
    st_ = St::Preview;
    return boardStatus();
  }
  if (c == "board.status") return boardStatus();
  if (c == "board.cancel") {
    boardOn_ = false;
    std::lock_guard<std::mutex> l(cfgMu_); loadCorrection();
    std::lock_guard<std::mutex> q(boardMu_); board_ = {};
    return ok();
  }
  if (c == "board.solve") {
    std::lock_guard<std::mutex> l(boardMu_);
    if (board_.step < kStepCount) throw Error("Es fehlen noch Aufnahmen");
    board_.result = solveBoard(board_.views, a["pitch"].d());
    auto& r = *board_.result;
    LOGI("scan", "Platte: %d Aufnahmen, Punktabstand %.4f mm, Massfehler %.3f -> %.3f %%, Ebenheit %.4f -> %.4f mm %s", r.views, r.pitchMeasured, r.scaleBefore, r.scaleAfter, r.flatBefore, r.flatAfter, r.message.c_str());
    return boardJson(r);
  }
  if (c == "board.apply") {
    BoardResult r;
    { std::lock_guard<std::mutex> l(boardMu_); if (!board_.result || !board_.result->ok) throw Error("Es liegt kein gültiges Ergebnis vor"); r = *board_.result; }
    if (work_.empty()) throw Error("Kein Speicherort für die Kalibrierung");
    Json all = Json::object();
    try { std::string s = readFile(work_ + "/calibration.json"); if (!s.empty()) all = Json::parse(s); } catch (const std::exception&) {}
    Json k = boardJson(r); k["k"] = r.corr.k; k["e"] = r.corr.e; k["q"] = Json::vec(r.corr.q, 3); k["time"] = (int64_t)::time(nullptr);
    all[serial()][stereo_ ? "stereo" : "chip"] = k;
    std::string s = all.dump(); writeFile(work_ + "/calibration.json", s.data(), s.size());
    boardOn_ = false;
    std::lock_guard<std::mutex> l(cfgMu_); loadCorrection();
    if (corr_.identity() && !r.corr.identity()) throw Error("Die Kalibrierung konnte nicht gespeichert werden");
    return ok();
  }
  if (c == "board.reset") {
    Json all = Json::object(), rest = Json::object();
    try { std::string s = readFile(work_ + "/calibration.json"); if (!s.empty()) all = Json::parse(s); } catch (const std::exception&) {}
    for (auto& e : all.fields()) if (e.first != serial()) rest[e.first] = e.second;
    std::string s = rest.dump(); writeFile(work_ + "/calibration.json", s.data(), s.size());
    if (streaming_) { std::lock_guard<std::mutex> l(cfgMu_); loadCorrection(); }
    LOGI("scan", "Eigene Kalibrierung gelöscht, Werkswerte gelten wieder");
    return ok();
  }
  throw Error("Unbekannter Befehl: " + c);
}
Json ScannerSession::boardStatus() {
  std::lock_guard<std::mutex> l(boardMu_);
  Json j = Json::object(); auto& b = board_;
  const bool done = b.step >= kStepCount;
  j["active"] = boardOn_.load(); j["done"] = done; j["step"] = b.step; j["steps"] = kStepCount; j["have"] = b.have; j["need"] = kNeed;
  j["text"] = done ? "Alle Aufnahmen sind da" : kSteps[b.step].text; j["direction"] = done ? 0 : kSteps[b.step].dir; j["target"] = done ? 0.f : kSteps[b.step].dist;
  j["hint"] = b.hint; j["good"] = b.good; j["distance"] = b.distance; j["tilt"] = b.tilt; j["dots"] = b.dots;
  Json s = Json::array(); for (auto& p : b.seen) { s.push(p.x()); s.push(p.y()); } j["seen"] = s;      // 0..1 im Farbbild
  return j;
}
/// Läuft im Verarbeitungsthread unter cfgMu_: Platte suchen und passende Aufnahmen von selbst übernehmen.
void ScannerSession::boardFrame(const ImageU16& raw, const Bundle& b) {
  const double now = nowSec();
  { std::lock_guard<std::mutex> l(boardMu_); if (board_.step >= kStepCount || now - board_.tLook < 0.2) return; board_.tLook = now; }
  auto say = [&](const std::string& t) { std::lock_guard<std::mutex> l(boardMu_); board_.hint = t; board_.good = false; board_.last.reset(); };
  if (!b.color || b.color->fmt != Fmt::Mjpg) return say("Warte auf das Farbbild …");
  if (std::fabs(b.color->t - b.depth->t) > 0.045) return;
  ImageU8 g = jpegDecode(b.color->data.data(), b.color->size, 1, 1);
  if (g.empty()) return;
  ImageF z; downsampleDepth(raw, lawBase_, liveDiv_, z);
  ImageU8 dummy(8, 8, 3), reg; Image<Vec2f> uv;
  registerColor(z, rigLive_, dummy, reg, &uv);
  std::string why; std::vector<Marker2D> seen;
  auto v = analyseBoard(z, rigLive_, uv, g, (float)g.w / rigLive_.cw, &why, &seen);
  std::lock_guard<std::mutex> l(boardMu_);
  auto& B = board_;
  B.seen.clear(); for (size_t i = 0; i < seen.size() && i < 250; i++) B.seen.push_back({seen[i].u / rigLive_.cw, seen[i].v / rigLive_.ch});
  B.good = false;
  if (!v) { B.hint = why; B.dots = 0; B.last.reset(); return; }
  B.distance = v->distance; B.tilt = v->tilt; B.dots = v->dots;
  const BoardStep& S = kSteps[B.step];
  const bool steady = B.last && b.depth->t - B.lastT < 1.2 && std::fabs(B.last->distance - v->distance) < 1.5f && std::fabs(B.last->tilt - v->tilt) < 1.f;
  B.last = *v; B.lastT = b.depth->t;
  const float tol = S.dir ? 0.2f : 0.08f, rel = v->distance / S.dist - 1;
  // Neigungsrichtung aus der Ebene 1/z = L·(x,y,1): L.x > 0 heisst rechts näher, L.y > 0 unten näher
  const Eigen::Vector3d L = v->A.topLeftCorner<3, 3>().ldlt().solve(v->b.head<3>());
  if (rel < -tol) B.hint = "Weiter weg gehen"; else if (rel > tol) B.hint = "Näher herangehen";
  else if (!S.dir && v->tilt > 9) B.hint = "Gerade ausrichten: Scanner senkrecht über die Platte halten";
  else if (S.dir && v->tilt < 11) B.hint = "Stärker neigen (etwa 20 Grad)";
  else if (S.dir && v->tilt > 38) B.hint = "Etwas weniger neigen (etwa 20 Grad)";
  else if (S.dir && ((S.dir <= 2 ? std::fabs(L.x()) < 1.2 * std::fabs(L.y()) || (L.x() > 0) != (S.dir == 1) : std::fabs(L.y()) < 1.2 * std::fabs(L.x()) || (L.y() < 0) != (S.dir == 3)))) B.hint = "In die andere Richtung neigen";
  else if (!steady) B.hint = "Ruhig halten …";
  else {
    B.good = true; B.hint = "Gut so, halten …";
    B.views.push_back(std::move(*v));
    if (++B.have >= kNeed) { B.step++; B.have = 0; B.last.reset(); }
  }
}
Json ScannerSession::diagDump(const std::string& dir) {
  mkdir(dir.c_str(), 0775);
  Json files = Json::array();
  auto put = [&](const std::string& n, const void* d, size_t k) { writeFile(dir + "/" + n, d, k); files.push(dir + "/" + n); };
  if (!rawDesc_.empty()) put("usb_descriptors.bin", rawDesc_.data(), rawDesc_.size());
  std::string txt;
  if (auto d = dev()) {
    txt += d->desc().summary() + "\n";
    txt += "Firmware " + d->version().firmware + " Hardware " + d->version().hardware + " Chip " + d->version().depthChip + " Name " + d->version().name + "\n";
    for (auto& m : d->modes()) txt += "Betriebsart " + m.name + (m.name == d->currentMode() ? " (aktiv)" : "") + "\n";
    for (auto& c : d->controls()) txt += "Regler " + c.key + " = " + std::to_string(c.value) + " (" + std::to_string(c.min) + ".." + std::to_string(c.max) + ")\n";
    for (int i = 0; i < 3; i++) { auto s = d->stats((StreamId)i); txt += "Strom " + std::to_string(i) + ": Bilder " + std::to_string(s.frames) + " fehlerhaft " + std::to_string(s.bad) + " USB-Fehler " + std::to_string(s.urbErrors) + " fps " + std::to_string(s.fps) + "\n"; }
    if (auto* x = d->xu()) for (uint32_t id : {ListDepthCalib, ListCameraParams, ListD2C, ListModes}) if (auto v = x->readList(id)) put("list_" + std::to_string(id) + ".bin", v->data(), v->size());
  }
  txt += "Modell " + rigRaw_.toJson() + "\nStatus " + status().dump() + "\n\nProtokoll:\n";
  uint64_t next = 0;
  for (auto& s : logLines(0, &next)) txt += s + "\n";
  put("bericht.txt", txt.data(), txt.size());
  FramePtr f[3];
  { std::lock_guard<std::mutex> l(frMu_); for (int i = 0; i < 3; i++) f[i] = lastRaw_[i]; }
  const char* n[3] = {"strom1_tiefe", "strom3_ir", "strom5_farbe"};
  for (int i = 0; i < 3; i++) if (f[i]) put(std::string(n[i]) + "_" + fmtName(f[i]->fmt) + "_" + std::to_string(f[i]->w) + "x" + std::to_string(f[i]->h) + (f[i]->fmt == Fmt::Mjpg ? ".jpg" : ".raw"), f[i]->data.data(), f[i]->size);
  Json r = Json::object(); r["files"] = files;
  return r;
}
}  // namespace scany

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
    if (!s.empty()) try {
      // Einträge der Version 1.0.0 (ohne Kennzahl) gelten nicht mehr: dort bedeuteten Tiefenquelle und Spiegelung etwas anderes
      Json j = Json::parse(s);
      if (j["v"].i() >= 2) { preferred_ = j["source"].s(); mirror_ = j["mirror"].i(-1); }
      if (j["v"].i() >= 2 && j.has("pair")) for (auto& e : j["pair"].fields()) { PairCfg c; c.sign = e.second["sign"].i() ? 1 : 0; c.flipOther = e.second["flipOther"].i() ? 1 : 0; c.dy = std::clamp(e.second["dy"].i(), -3, 3); pairSaved_[e.first] = c; }
    } catch (const std::exception&) {}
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
  if (c == "thermal") { const int lv = std::clamp(a["level"].i(), 0, 6); if (lv != thermal_.exchange(lv)) LOGI("scan", "Wärmestufe des Handys: %d – höchstens %d Bilder/s", lv, rateCap()); return ok(); }
  if (c == "scan.pause") { if (st_ == St::Scanning) { st_ = St::Paused; logPerf("Pause"); std::lock_guard<std::mutex> v(volMu_); saveJson(false); } return ok(); }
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
    const int m = v == "on" ? 1 : v == "off" ? 0 : -1, old = mirror_.exchange(m);
    saveScannerJson();
    // wirkt auf das Arbeitssystem: laufende Vorschau neu aufsetzen (nie mitten in einem Scan)
    if ((m == 1) != (old == 1) && streaming_ && st_ != St::Scanning && st_ != St::Paused) { stopStreams(); startStreams(); st_ = St::Preview; }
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
    else if (src == "auto") {
      // Geräte mit „Binocular“-Betriebsarten (Otter) liefern die Tiefe wie in der Originalsoftware aus zwei Infrarotbildern
      std::string pref; { std::lock_guard<std::mutex> q(prefMu_); pref = preferred_; }
      src = !pref.empty() ? pref : d->hasBinocular() ? "stereo" : "chip";
    }
    std::string range = prof_.range, other = range == "Close_range" ? "Long_range" : "Close_range";
    if (src == "chip" && !d->hasMode(range, "Default")) src = "stereo";
    if (src == "stereo" && !d->hasMode(range, "Binocular") && d->hasMode(range, "Default")) src = "chip";
    const char* kind = src == "stereo" ? "Binocular" : "Default";
    if (!d->hasMode(range, kind) && d->hasMode(other, kind)) range = other;
    if (d->hasMode(range, kind)) d->selectMode(range, kind);
    else LOGW("scan", "Betriebsart %s/%s fehlt, bleibe bei %s", range.c_str(), kind, d->currentMode().c_str());
    if (d->gone()) throw Error("Der Scanner meldet sich nach dem Umschalten neu an …");
    const bool stereo_ = src == "stereo";
    // Arbeitssystem: üblich ist das Farbbild; „Spiegelung: Ein“ rechnet im Werkssystem (Ergebnis seitenverkehrt dazu)
    const bool natural = before == St::Scanning || before == St::Paused ? workNatural_ : mirror_ != 1;
    const std::string modeName = d->currentMode();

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
    workNatural_ = natural;
    // Die Werksdaten gelten für die Bezugskamera: im Stereo-Betrieb das Infrarotbild der Schnittstelle 3
    const StreamConfig& refCfg = stereo_ ? p.ir : p.depth;
    rigRaw_ = buildRig(factory_, refCfg.w, refCfg.h, p.color.w, p.color.h, natural);
    if (p.color.fmt == Fmt::Unknown) rigRaw_.hasColor = false;
    if (stereo_) {
      if (!(before == St::Scanning || before == St::Paused)) {
        std::lock_guard<std::mutex> q(prefMu_);
        auto it = pairSaved_.find(modeName);
        pair_ = it != pairSaved_.end() ? it->second : PairCfg{};
        pair_.known = false;                 // gemerkte Lage gilt als Annahme, bis die Schnellprobe sie bestätigt
      }
      rigRaw_ = stereoRig(rigRaw_);
      law_ = stereoLaw(rigRaw_);
      setStereoGrid();
    } else {
      law_ = chipLaw(rigRaw_, p.depth.fmt);
      rigStore_ = rigRaw_;
      liveDiv_ = p.depth.w >= 1000 ? 2 : 1;
      rigLive_ = rigStore_.scaled(1.f / liveDiv_);
      rigTrack_ = rigLive_.scaled(0.5f);
      if (!(before == St::Scanning || before == St::Paused)) { chipFlip_ = -1; chipVotes_ = 0; }
    }
    lawBase_ = law_;
    loadCorrection();
    {
      std::lock_guard<std::mutex> l(frMu_);
      qd_.clear(); qi_.clear(); qc_.clear();
      streamGen_++;
      dropped_ = 0;
      pairPeriod_ = 1.0 / std::max(5, std::min(p.depth.fps > 0 ? p.depth.fps : fps, p.ir.fps > 0 ? p.ir.fps : fps));
      nextDue_ = 0; fpsCfg_ = fps;
      pairDtSum_ = pairDtMax_ = pairPtsSum_ = 0; pairN_ = pairMiss_ = 0;
    }
    covMax_ = 0; mbBytes_ = 0; mbT_ = 0; aeExp_ = 0; aeGain_ = 0;
    probeT_ = 0; rangeHint_ = 0; noMatch_ = false; probeZ_ = 0;
    tDepthOk_ = nowSec();
    cl.unlock();
    if (stereo_) if (auto* x = d->xu()) {
      // Die Werksdaten gelten für den Auslieferungszustand (Infrarotbilder seitenverkehrt, Eigenschaft 18 = 1). Nur lesen, nie ändern.
      auto m18 = x->getProp(PropIrMirror), m112 = x->getProp(PropIrRightMirror);
      LOGI("scan", "Spiegelung der Infrarotbilder laut Scanner: %d / %d", m18 ? m18->cur : -1, m112 ? m112->cur : -1);
      if (m18 && m18->cur == 0) LOGW("scan", "Der Scanner meldet ungespiegelte Infrarotbilder – ungewöhnlich; falls keine Tiefe entsteht, Scanner neu einstecken");
    }
    d->start(p, [this](StreamId s, FramePtr f) { onFrame(s, std::move(f)); });
    streaming_ = true;
    streamT0_ = nowSec();
    LOGI("scan", "Kameras laufen: %s, %s, %s %dx%d@%d, IR %s %dx%d@%d, Arbeitssystem %s", d->currentMode().c_str(), stereo_ ? "Tiefe aus zwei Infrarotbildern" : "Tiefe vom Chip", fmtName(p.depth.fmt), p.depth.w, p.depth.h,
         d->config(StreamId::Depth).fps, fmtName(p.ir.fmt), p.ir.w, p.ir.h, d->config(StreamId::Ir).fps, natural ? "Farbbild" : "Werkssystem (gespiegelt)");
    if (before != St::Scanning && before != St::Paused) st_ = St::Preview;
    { std::lock_guard<std::mutex> l(uiMu_); error_.clear(); }
  } catch (const std::exception& e) {
    if (before != St::Scanning && before != St::Paused) { st_ = St::Error; std::lock_guard<std::mutex> l(uiMu_); error_ = e.what(); }
    LOGE("scan", "Start der Kameras fehlgeschlagen: %s", e.what());
    throw;
  }
}
/// Ausgabepunkt i des Stereo-Vergleichs liegt bei Vollbild-Pixel step*i; muss das Ergebnis gespiegelt werden, bei step*i + step-1.
void ScannerSession::setStereoGrid() {
  const RigModel& s = rigRaw_;
  const int step = s.w >= 1000 ? 2 : 1;
  const bool flip = (pair_.sign == 0) != workNatural_;
  rigStore_ = s;
  if (step == 2) { rigStore_.w /= 2; rigStore_.h /= 2; rigStore_.fx /= 2; rigStore_.fy /= 2; rigStore_.cx = (s.cx - (flip ? 1 : 0)) / 2; rigStore_.cy = s.cy / 2; }
  // Für jedes Bild wird nur ein Viertel der Punkte gerechnet (jeder vierte Vollbild-Pixel, in der Mitte der 2x2-Blöcke des
  // Speicherrasters); das dichte Tiefenbild entsteht nur für Schlüsselbilder. Verfolgt wird auf demselben Raster wie bisher.
  liveDiv_ = step == 2 ? 2 : 1;
  rigLive_ = liveDiv_ == 2 ? rigStore_.scaled(0.5f) : rigStore_;
  rigTrack_ = liveDiv_ == 2 ? rigLive_ : rigLive_.scaled(0.5f);
}
void ScannerSession::saveScannerJson() {
  if (work_.empty()) return;
  Json j = Json::object(), p = Json::object();
  {
    std::lock_guard<std::mutex> q(prefMu_);
    j["source"] = preferred_;
    for (auto& e : pairSaved_) { Json c = Json::object(); c["sign"] = e.second.sign; c["flipOther"] = e.second.flipOther; c["dy"] = e.second.dy; p[e.first] = c; }
  }
  j["mirror"] = mirror_.load(); j["pair"] = p; j["v"] = 2;
  std::string t = j.dump(); writeFile(work_ + "/scanner.json", t.data(), t.size());
}
/// Wie liegen die beiden Infrarotbilder zueinander? Die Werksdaten sagen es nicht ausdrücklich, also wird es an den Bildern selbst
/// geprüft: Die Schnellprobe sucht das Punktmuster des Bezugsbildes im zweiten Bild – in der erwarteten Lage und, wenn dort nichts
/// passt, in den drei anderen denkbaren (Richtung umgekehrt und/oder zweites Bild seitenverkehrt). Läuft nur, bis die Lage bestätigt
/// ist oder solange trotz sichtbarem Muster keine Tiefe entsteht; dann liefert sie auch den Hinweis „zu nah / zu weit“.
void ScannerSession::probePair(const uint8_t* A, const uint8_t* B, int w, int h) {
  const double now = nowSec();
  const bool starving = now - std::max(tDepthOk_.load(), streamT0_) > 1.2;
  if (pair_.known && !starving) return;
  if (now - probeT_ < (pair_.known ? 1.5 : 0.35)) return;
  probeT_ = now;
  static thread_local ImageU8 a, b, bf;
  flipGrey(A, w, h, a, false); flipGreyShift(B, w, h, b, false, pair_.dy);       // mit dem bisher bekannten Zeilenausgleich
  const float zMin = prof_.zMin * 0.9f, zMax = zCut_ > 0 ? std::min(zCut_, prof_.zMax) : prof_.zMax;
  StereoProbe r[4]; bool have[4] = {};
  // Nummer = sign + 2*flipOther. sign 0 heisst: in den gelieferten Bildern gilt x(andere) - x(Bezug) = Disparität.
  auto run = [&](int i, bool rows) {
    if ((i & 2) && bf.empty()) flipGreyShift(B, w, h, bf, true, pair_.dy);
    r[i] = probeStereo(a, (i & 2) ? bf : b, rigRaw_, zMin, zMax, !(i & 1), rows); have[i] = true;
  };
  const int cur = pair_.sign + 2 * pair_.flipOther;
  run(cur, true);
  // Gute Übereinstimmung in der angenommenen Lage genügt. Liegt das zweite Bild anders herum, liefert nur die andere Spiegelung
  // Treffer. Die Richtung der Verschiebung ist durch die Anordnung der Kameras festgelegt (Werksdaten); widerlegen können sie
  // nur Treffer, die in der Gegenrichtung unmöglich wären (Objekte näher als der halbe Abgleichabstand).
  auto good = [](const StereoProbe& q) { return q.matched >= 120 && q.coverage >= 0.2f; };
  auto refutes = [&](int i) { return r[i].decisive >= 100 && r[i].decisive >= 3 * std::max(30, r[i ^ 1].decisive); };
  int best = cur;
  if (!pair_.known && r[cur].candidates >= 200) {
    if (!good(r[cur])) {
      for (int i = 0; i < 4; i++) if (i != cur) run(i, false);
      const int o0 = cur ^ 2, o1 = cur ^ 3;                               // andere Spiegelung des zweiten Bildes: gleiche / andere Richtung
      const int mSame = std::max(r[cur].matched, r[cur ^ 1].matched), mOther = std::max(r[o0].matched, r[o1].matched);
      if (mOther >= 120 && mOther >= 3 * std::max(40, mSame)) best = refutes(o1) ? o1 : o0;
      else if (refutes(cur ^ 1)) best = cur ^ 1;
    } else {
      run(cur ^ 1, false);
      if (refutes(cur ^ 1)) best = cur ^ 1;
    }
    bf = ImageU8();
  }
  const bool scanning = st_ == St::Scanning || st_ == St::Paused;
  if (best != cur) {
    LOGW("scan", "Infrarotbilder liegen anders als erwartet: Lage %d (%d Treffer, %d eindeutig, von %d) statt %d (%d Treffer, %d eindeutig)%s", best, r[best].matched, r[best].decisive, r[best].candidates, cur, r[cur].matched, r[cur].decisive,
         scanning ? " – wird nach dem Scan übernommen" : "");
    if (!scanning) {
      pair_.sign = best & 1; pair_.flipOther = best >> 1; pair_.dy = 0; pair_.known = false;
      setStereoGrid();
      probeT_ = 0;                             // gleich noch einmal mit Zeilenmessung
    }
  } else {
    const StereoProbe& q = r[cur];
    // Zeilenversatz zwischen den beiden Bildern (am Fernbereich des Otter eine Zeile): gilt, sobald er sich klar messen lässt –
    // auch wenn die Übereinstimmung seinetwegen noch schwach ist. Gemessen wird der Rest gegenüber dem bisherigen Ausgleich.
    bool rowsChanged = false;
    if (!scanning && q.rowSamples >= 60 && q.rowSpread < 0.6f && std::fabs(q.rowOffset) > 0.6f) {
      const int dy = std::clamp(pair_.dy + (int)std::lround(q.rowOffset), -4, 4);
      if (dy != pair_.dy) {
        LOGI("scan", "Zeilenversatz der Infrarotbilder: %d Zeilen (Rest %.2f px, Streuung %.2f, %d Messungen)", dy, q.rowOffset, q.rowSpread, q.rowSamples);
        pair_.dy = dy; pair_.known = false; rowsChanged = true; probeT_ = 0;
      }
    }
    if (!rowsChanged && good(q) && !pair_.known) {
      LOGI("scan", "Bildpaar bestätigt: Lage %d, %d Treffer (%d eindeutig) von %d, Abstand im Mittel %.0f mm, Zeilenausgleich %d (Rest %.2f px, Streuung %.2f, %d Messungen)%s", cur, q.matched, q.decisive, q.candidates, q.zMedian, pair_.dy,
           q.rowOffset, q.rowSpread, q.rowSamples, q.rowSamples >= 60 && q.rowSpread >= 0.6f ? " – Bilder sind nicht zeilengleich, die Tiefe kann lückenhaft sein" : "");
      pair_.known = true;
      std::string mode; if (auto d = dev()) mode = d->currentMode();
      if (!mode.empty()) { { std::lock_guard<std::mutex> g(prefMu_); pairSaved_[mode] = pair_; } saveScannerJson(); }
    }
  }
  // Hinweise für die Anzeige, solange keine Tiefe entsteht
  const StereoProbe& q = r[best];
  if (!pair_.known && now - streamT0_ > 2 && now - pairLogT_ > 5 && !starving) {
    pairLogT_ = now;
    LOGI("scan", "Bildpaar noch nicht bestätigt (Lage %d: %d Treffer, %d eindeutig, von %d; Abstand %.0f mm)", cur, q.matched, q.decisive, q.candidates, q.zMedian);
  }
  if (starving) {
    if (q.matched >= 80) { rangeHint_ = q.tooNear > 0.6f ? -1 : q.tooFar > 0.6f ? 1 : 0; probeZ_ = q.zMedian; noMatch_ = false; }
    else {
      rangeHint_ = 0; probeZ_ = 0;
      bool all = true; for (int i = 0; i < 4; i++) all = all && have[i];
      noMatch_ = all && q.candidates >= 400;
    }
    if (now - pairLogT_ > 5) {
      pairLogT_ = now;
      LOGI("scan", "Keine Tiefe: Probe Lage %d %d/%d Treffer, davor %.0f %%, dahinter %.0f %%, Abstand %.0f mm; andere Lagen %d %d %d %d", best, q.matched, q.candidates, 100 * q.tooNear, 100 * q.tooFar, q.zMedian,
           have[0] ? r[0].matched : -1, have[1] ? r[1].matched : -1, have[2] ? r[2].matched : -1, have[3] ? r[3].matched : -1);
    }
  }
}
/// Chip-Tiefe und Infrarotbild müssen gleich liegen: Gültige Tiefe gibt es dort, wo das Punktmuster sichtbar ist. Stimmt die
/// gespiegelte Maske deutlich besser mit dem hellen Bereich des Infrarotbildes überein, liegt die Tiefe seitenverkehrt.
void ScannerSession::checkChipFlip(const ImageU16& raw, const ImageU8& ir) {
  const int gw = 48, gh = 30;
  if (raw.w < gw * 4 || ir.w < gw * 4) return;
  float m[gw * gh], v[gw * gh]; double sm = 0, sv = 0;
  for (int gy = 0; gy < gh; gy++) for (int gx = 0; gx < gw; gx++) {
    int n = 0, k = 0, t = 0, u = 0;
    for (int y = gy * raw.h / gh; y < (gy + 1) * raw.h / gh; y += 2) for (int x = gx * raw.w / gw; x < (gx + 1) * raw.w / gw; x += 2) { n++; k += raw.at(x, y) != 0; }
    for (int y = gy * ir.h / gh; y < (gy + 1) * ir.h / gh; y += 2) for (int x = gx * ir.w / gw; x < (gx + 1) * ir.w / gw; x += 2) { u++; t += ir.at(x, y); }
    m[gy * gw + gx] = n ? (float)k / n : 0; v[gy * gw + gx] = u ? (float)t / u : 0;
    sm += m[gy * gw + gx]; sv += v[gy * gw + gx];
  }
  sm /= gw * gh; sv /= gw * gh;
  if (sm < 0.03 || sm > 0.9) return;                      // zu wenig oder überall Tiefe: sagt nichts aus
  double same = 0, mir = 0, vm = 0, vv = 0;
  for (int gy = 0; gy < gh; gy++) for (int gx = 0; gx < gw; gx++) {
    double a = m[gy * gw + gx] - sm, f = m[gy * gw + gw - 1 - gx] - sm, c = v[gy * gw + gx] - sv;
    same += a * c; mir += f * c; vm += a * a; vv += c * c;
  }
  if (vm < 1e-6 || vv < 1e-6) return;
  same /= std::sqrt(vm * vv); mir /= std::sqrt(vm * vv);
  if (std::max(same, mir) < 0.3 || std::fabs(same - mir) < 0.2) return;
  chipVotes_ += mir > same ? 1 : -1;
  if (std::abs(chipVotes_) < 6) return;
  if (chipVotes_ > 0 && st_ != St::Scanning && st_ != St::Paused) {
    // die bisherige Annahme war falsch: ab jetzt anders herum dekodieren
    chipFlip_ = 1; LOGW("scan", "Chip-Tiefe liegt seitenverkehrt zum Infrarotbild (Übereinstimmung %.2f gegen %.2f) – wird berücksichtigt", mir, same);
  } else if (chipVotes_ < 0) { chipFlip_ = 0; LOGI("scan", "Chip-Tiefe und Infrarotbild liegen gleich (Übereinstimmung %.2f gegen %.2f)", same, mir); }
  chipVotes_ = 0;
}
/// Klartext, warum gerade keine Tiefe entsteht (leer = kein besonderer Grund bekannt).
std::string ScannerSession::depthHint() const {
  if (!streaming_ || nowSec() - std::max(tDepthOk_.load(), streamT0_) < 2.0) return {};
  char t[200]; const int hint = rangeHint_; const float z = probeZ_;
  if (hint < 0) {
    if (!strcmp(prof_.range, "Long_range")) snprintf(t, sizeof t, "Zu nah (etwa %.0f cm). Mindestens %.0f cm Abstand halten oder für kleine Objekte die Grösse «Klein» wählen.", z / 10, prof_.zMin / 10);
    else snprintf(t, sizeof t, "Zu nah (etwa %.0f cm). Mindestens %.0f cm Abstand halten.", z / 10, prof_.zMin / 10);
    return t;
  }
  if (hint > 0) { snprintf(t, sizeof t, "Zu weit weg (etwa %.0f cm). Höchstens %.0f cm Abstand halten.", z / 10, prof_.zMax / 10); return t; }
  if (noMatch_) return "Das Punktmuster ist sichtbar, aber die Tiefe lässt sich nicht berechnen. Bitte unter Einstellungen > Diagnose ein Diagnosepaket erstellen.";
  if (irP98_ < 40) { snprintf(t, sizeof t, "Kein Objekt im Messbereich. Scanner im Abstand von %.0f–%.0f cm auf das Objekt richten.", prof_.optMin / 10, prof_.optMax / 10); return t; }
  return {};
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

/// Eine Zeile fürs Protokoll (und damit fürs Diagnosepaket): wie schnell die Aufnahme lief und wo die Rechenzeit blieb.
void ScannerSession::logPerf(const char* when) {
  auto v = [&](int i) { return stage_[i].load(); };
  LOGI("scan", "%s: zuletzt %.0f Bilder/s verarbeitet (Grenze %d, Kameras %d), %.0f ms je Bild – Stereo %.1f, Tiefe %.1f, Farbe %.1f, Lage %.1f, Modell %.1f, Live-Netz %.1f, Schlüsselbild %.1f, Anzeige %.1f; Wärmestufe %d",
       when, fpsScan_.load(), rateCap(), fpsCfg_.load(), procScan_.load(), v(0), v(1), v(2), v(6), v(7), v(8), v(4), v(5), thermal_.load());
}
/// Obergrenze der verarbeiteten Bilder je Sekunde: die gewählte Bildrate; in der Vorschau genügen 15, und wenn das Handy warm
/// wird, schont eine tiefere Rate den Prozessor, bevor Android selbst drosselt.
int ScannerSession::rateCap() const {
  int cap = std::max(5, fpsCfg_.load());
  if (st_ != St::Scanning) cap = std::min(cap, 15);
  const int th = thermal_;
  if (th >= 3) cap = std::min(cap, 10); else if (th == 2) cap = std::min(cap, 15);
  return cap;
}
/// true = dieses Bild auslassen (frMu_ gehalten)
bool ScannerSession::skipForRate(double t) {
  const double period = 1.0 / rateCap();
  if (nextDue_ > t + 1.0) nextDue_ = 0;                    // Zeitsprung (Kameras neu gestartet)
  if (t < nextDue_ - 0.25 * pairPeriod_) return true;
  nextDue_ = std::max(nextDue_ + period, t + period - pairPeriod_);
  return false;
}

bool ScannerSession::nextBundle(Bundle& b) {
  std::unique_lock<std::mutex> l(frMu_);
  auto ready = [&] { return !run_ || (stereo_ ? !qd_.empty() && !qi_.empty() : !qd_.empty()); };
  if (!frCv_.wait_for(l, std::chrono::milliseconds(100), ready) || !run_ || !ready()) return false;
  b = {};
  if (stereo_) {
    // Beide Kameras belichten gleichzeitig: zusammen gehört das Paar mit dem kleinsten Zeitabstand (nächster Nachbar).
    double best = 1e9; size_t bi = 0, bj = 0;
    for (size_t i = 0; i < qd_.size(); i++) for (size_t j = 0; j < qi_.size(); j++) { double d = std::fabs(qd_[i]->t - qi_[j]->t) - 1e-4 * i; if (d < best) { best = d; bi = i; bj = j; } }
    const double per = pairPeriod_;
    if (best > 0.2 * per) {   // zusammengehöriges Bild ist vielleicht noch unterwegs
      if (qd_.size() < 2 || qi_.size() < 2) { l.unlock(); usleep(1500); return false; }
      if (best > 0.45 * per) {             // kein Partner: das ältere Einzelbild verwerfen
        if (qd_.front()->t < qi_.front()->t) qd_.pop_front(); else qi_.pop_front();
        dropped_++; pairMiss_++;
        return false;
      }
    }
    if (skipForRate(qd_[bi]->t)) { qd_.erase(qd_.begin(), qd_.begin() + bi + 1); qi_.erase(qi_.begin(), qi_.begin() + bj + 1); return false; }
    b.depth = qd_[bi]; b.ir = qi_[bj];
    { double dt = b.depth->t - b.ir->t; pairDtSum_ += dt; pairDtMax_ = std::max(pairDtMax_, std::fabs(dt)); pairPtsSum_ += (double)(int32_t)(b.depth->pts - b.ir->pts); pairN_++; }
    qd_.erase(qd_.begin(), qd_.begin() + bi + 1); qi_.erase(qi_.begin(), qi_.begin() + bj + 1);
  } else {
    if (skipForRate(qd_.back()->t)) { qd_.clear(); return false; }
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
    if (t1 - fpsT > 1) { fpsTrack_ = (float)(fpsN / (t1 - fpsT)); fpsT = t1; fpsN = 0; if (st_ == St::Scanning) { fpsScan_ = fpsTrack_; procScan_ = procMs_; } }
    fpsN++;
  }
}

void ScannerSession::process(Bundle& b) {
  std::lock_guard<std::mutex> cfgLock(cfgMu_);
  // Puffer wiederverwenden. Als Referenzen, damit Lambdas in parallelFor dieselben Bilder sehen.
  struct Buf { ImageU16 raw, tmp16, kraw; ImageU8 a8, b8, ir, reg, half; ImageF zl; Image<Vec2f> uv; TrackFrame tf; };
  static thread_local Buf buf;
  auto &raw = buf.raw, &tmp16 = buf.tmp16, &kraw = buf.kraw; auto &a8 = buf.a8, &b8 = buf.b8, &ir = buf.ir, &reg = buf.reg, &half = buf.half; auto& zl = buf.zl; auto& uv = buf.uv; auto& tf = buf.tf;
  const ScanProfile prof = prof_;
  const RigModel &store = rigStore_, &live = rigLive_, &track = rigTrack_;
  const DepthLaw law = law_; const int div = liveDiv_; const bool stereo = stereo_;
  if (stereo != (b.depth->fmt == Fmt::Grey)) return;     // Bild stammt noch aus der vorigen Betriebsart
  if (b.depth->w < 16) return;
  float zMax = zCut_ > 0 ? std::min(zCut_, prof.zMax) : prof.zMax;
  DepthFilter df; df.zMin = prof.zMin * 0.9f; df.zMax = zMax;
  double tl = nowSec();
  // Gleitendes Mittel in ms. Die Werte der Aufnahme werden nur während der Aufnahme fortgeschrieben: So stehen sie danach noch
  // im Status und damit im Diagnosepaket.
  const bool scanningNow = st_ == St::Scanning;
  auto lap = [&](int i) { const double n = nowSec(); if (scanningNow) stage_[i] = stage_[i] * 0.9f + (float)(n - tl) * 100.f; tl = n; };
  // Sparbetrieb: Tiefe für jedes Bild nur auf dem Anzeigeraster, dicht erst für ein Schlüsselbild (nicht beim Kalibrieren)
  const bool sparse = stereo && div == 2 && !boardOn_;
  StereoOptions so;
  bool stereoFlip = false;
  if (stereo) {
    // A: Bezugskamera (Schnittstelle 3, für sie gelten die Werksdaten), B: zweite Kamera (Schnittstelle 1)
    const int w = b.ir->w, h = b.ir->h;
    if (b.depth->w != w || b.depth->h != h || rigRaw_.w != w || b.ir->size < (size_t)w * h || b.depth->size < (size_t)w * h) return;
    const uint8_t *A = b.ir->data.data(), *B = b.depth->data.data();
    probePair(A, B, w, h);                       // prüft die Lage der beiden Bilder zueinander, solange sie nicht bestätigt ist
    const PairCfg pc = pair_;
    // Der Vergleich erwartet x(Bezug) - x(andere) = Disparität. Das gilt bei sign 0 in den gespiegelten Bildern.
    const bool mf = pc.sign == 0;
    flipGrey(A, w, h, a8, mf);
    flipGreyShift(B, w, h, b8, mf != (pc.flipOther != 0), pc.dy);
    so.zMin = df.zMin; so.zMax = df.zMax; so.step = w / store.w; so.iterations = 2;
    matcher_.search(a8, b8, rigRaw_, so);
    // Für Anzeige und Verfolgung genügt ein 7x7-Fenster (ein Drittel weniger Rechenzeit, an echten Bildern 0,13 statt 0,11 mm
    // Rauschen je Punkt); Schlüsselbilder für das Modell werden weiter mit 9x9 gerechnet.
    if (sparse) { StereoOptions sl = so; sl.window = 7; matcher_.refine(a8, b8, rigRaw_, sl, so.step * 2, tmp16, 1); }
    else matcher_.refine(a8, b8, rigRaw_, so, so.step, tmp16);
    const bool flip = stereoFlip = mf != workNatural_;        // Ergebnis liegt wie die verglichenen Bilder; ins Arbeitssystem bringen
    if (raw.w != tmp16.w || raw.h != tmp16.h) raw = ImageU16(tmp16.w, tmp16.h);
    parallelFor(raw.h, 32, [&](size_t y) { auto* s = tmp16.row((int)y); auto* d = raw.row((int)y); if (flip) for (int x = 0; x < raw.w; x++) d[x] = s[raw.w - 1 - x]; else memcpy(d, s, raw.w * 2); });
    if (!flip) ir = a8; else flipGrey(A, w, h, ir, workNatural_);
  } else {
    // Die Chip-Tiefe liegt wie das Infrarotbild im Werkssystem, ausser die Prüfung an den Bildern zeigt das Gegenteil
    decodeChipDepth(*b.depth, raw, workNatural_ != (chipFlip_ == 1));
    if (raw.w != store.w || raw.h != store.h) return;
    if (b.ir && b.ir->fmt == Fmt::Grey) flipGrey(b.ir->data.data(), b.ir->w, b.ir->h, ir, workNatural_); else ir = ImageU8();
    if (!ir.empty() && chipFlip_ < 0) checkChipFlip(raw, ir);
  }
  lap(0);
  if (sparse) {
    DepthFilter dl = df; dl.speckle = std::max(8, df.speckle / 4);       // gleiche Fläche auf dem gröberen Raster
    corr_.unwarp(raw, live, lawBase_);
    filterDepth(raw, law, live, dl);
    downsampleDepth(raw, law, 1, zl);
  } else {
    if (!boardOn_) corr_.unwarp(raw, store, lawBase_);
    filterDepth(raw, law, store, df);
    downsampleDepth(raw, law, div, zl);
    if (boardOn_) boardFrame(raw, b);
  }

  lap(1);
  // Kennzahlen
  size_t valid = 0;
  std::vector<float> c;
  for (int y = 0; y < zl.h; y += 2) for (int x = 0; x < zl.w; x += 2) if (float z = zl.at(x, y); z > 0) { valid++; if (std::abs(x - zl.w / 2) < zl.w / 8 && std::abs(y - zl.h / 2) < zl.h / 8) c.push_back(z); }
  float cov = 4.f * valid / (zl.w * zl.h);
  if (c.size() < 20) { c.clear(); for (int y = 0; y < zl.h; y += 4) for (int x = 0; x < zl.w; x += 4) if (zl.at(x, y) > 0) c.push_back(zl.at(x, y)); }
  float cz = 0;
  if (!c.empty()) { std::nth_element(c.begin(), c.begin() + c.size() / 2, c.end()); cz = c[c.size() / 2]; }
  covMax_ = std::max(covMax_, cov);
  if (cov > 0.02f) { tDepthOk_ = nowSec(); rangeHint_ = 0; noMatch_ = false; }

  // Farbe
  std::vector<Vec3f> mk;
  bool haveColor = false;
  const bool wantMarkers = cfg_.track == "marker" || cfg_.track == "hybrid";
  if (b.color && store.hasColor && b.color->fmt == Fmt::Mjpg) {
    half = decodeColor(store, b.color->data.data(), b.color->size, 3, 2);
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
    // ohne Tiefe sagt die Schnellprobe, ob das Objekt vor oder hinter dem Messbereich liegt
    distState_ = cov < 0.01f ? (rangeHint_ < 0 ? -2 : rangeHint_ > 0 ? 2 : 0) : cz < prof.optMin * 0.8f ? -2 : cz < prof.optMin ? -1 : cz > prof.optMax * 1.25f ? 2 : cz > prof.optMax ? 1 : 0;
  }
  if (!ir.empty() && nowSec() - lastAe_ > 0.25) autoExposure(ir);

  lap(2);
  // Verfolgung (auf dem Anzeigeraster, wenn das schon die Verfolgungsauflösung hat, sonst auf der halben)
  const bool trackFull = track.w == live.w;
  ImageF ztHalf;
  if (!trackFull) halveDepth(zl, ztHalf);
  const ImageF& zt = trackFull ? zl : ztHalf;
  ImageU8 gt;
  if (haveColor && st_ == St::Scanning) {
    gt = ImageU8(zt.w, zt.h);
    if (trackFull) for (int y = 0; y < zt.h; y++) for (int x = 0; x < zt.w; x++) { const uint8_t* p = &reg.at(x, y); gt.at(x, y) = (p[0] | p[1] | p[2]) ? (uint8_t)std::max(1, (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8) : 0; }
    else for (int y = 0; y < zt.h; y++) for (int x = 0; x < zt.w; x++) {
      int s = 0, n = 0;
      for (int k = 0; k < 4; k++) { const uint8_t* p = &reg.at(2 * x + (k & 1), 2 * y + (k >> 1)); if (p[0] | p[1] | p[2]) { s += (p[0] * 77 + p[1] * 150 + p[2] * 29) >> 8; n++; } }
      gt.at(x, y) = n >= 2 ? (uint8_t)std::max(1, s / n) : 0;
    }
  }
  if (st_ == St::Scanning) {
    tf.build(zt, track, haveColor ? &gt : nullptr);
    this->track(tf, zl, live, tf.n[0], haveColor ? reg : ImageU8(), mk, b.depth->t, b);
  }
  lap(3);
  // Schlüsselbild ablegen? (track() setzt goodRun_/kfs_)
  bool need = false;
  size_t kfN = 0;
  StoreItem it;
  if (st_ == St::Scanning) {
    std::lock_guard<std::mutex> l(volMu_);
    if (writer_ && tr_ == Track::Good && goodRun_ >= 2) {
      kfN = kfs_.size();
      need = kfs_.empty();
      if (!need) {
        const Keyframe& k = kfs_.back();
        Pose r = k.pose.inverse() * pose_;
        float ang = rotAngle(r.linear()), dist = (pose_.translation() - k.pose.translation()).norm(), ref = std::max(80.f, tf.centerZ);
        double dt = b.depth->t - k.t;
        need = ang > 0.045f || dist > 0.04f * ref || (dt > 0.5 && (ang > 0.012f || dist > 0.012f * ref));
        if (spin_ > 1.2f || speed_ > 350) need = need && (ang > 0.12f || dist > 0.12f * ref);      // schnelle Bewegung: nur wenn nötig
      }
      if (need) {
        it.k.t = b.depth->t; it.k.pose = pose_; it.k.fitness = fitness_; it.k.centerZ = tf.centerZ; it.k.markers = mk;
        it.k.sharp = 1.f / (1.f + speed_ / 60.f + spin_ / 0.25f);
      }
    }
  }
  if (need) {
    const ImageU16* kr = &raw;
    if (sparse) {
      // dichtes Tiefenbild dieses Bildes (die Suche ist schon gemacht) – ausserhalb der Sperre, damit die Anzeige nicht wartet
      matcher_.refine(a8, b8, rigRaw_, so, so.step, tmp16);
      if (kraw.w != tmp16.w || kraw.h != tmp16.h) kraw = ImageU16(tmp16.w, tmp16.h);
      const bool flip = stereoFlip;
      parallelFor(kraw.h, 32, [&](size_t y) { auto* s = tmp16.row((int)y); auto* d = kraw.row((int)y); if (flip) for (int x = 0; x < kraw.w; x++) d[x] = s[kraw.w - 1 - x]; else memcpy(d, s, kraw.w * 2); });
      corr_.unwarp(kraw, store, lawBase_);
      filterDepth(kraw, law, store, df);
      kr = &kraw;
    }
    std::lock_guard<std::mutex> l(volMu_);
    // inzwischen zurückgenommen, pausiert oder beendet? Dann gehört dieses Bild nicht mehr dazu.
    if (st_ == St::Scanning && writer_ && tr_ == Track::Good && kfs_.size() == kfN) {
      it.kf = kfs_.size();
      std::unique_lock<std::mutex> s(stMu_);
      if (store_.size() < 8) {
        it.raw = *kr;
        if (b.color) it.color = b.color;
        it.gen = storeGen_;
        kfs_.push_back(it.k);
        store_.push_back(std::move(it));
        stCv_.notify_one();
      } else dropped_++;
    }
  }
  lap(4);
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
  lap(5);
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

  double tInt = 0, tMesh = 0; const double tIn = nowSec();
  // Teilzeiten beim Verlassen festhalten (gleitendes Mittel wie in process())
  struct Note { ScannerSession* s; double& a; double& b; double t0; ~Note() { const double all = nowSec() - t0; auto put = [&](int i, double v) { s->stage_[i] = s->stage_[i] * 0.9f + (float)v * 100.f; }; put(6, all - a - b); put(7, a); put(8, b); } } note{this, tInt, tMesh, tIn};
  auto integrate = [&](float w) {
    const double i0 = nowSec();
    in.worldFromCam = pose_; in.weight = w;
    if (vol_->blockCount() >= 240000) warn("mem", "Speichergrenze erreicht – gröbere Auflösung oder kleineren Bereich scannen", 3);
    vol_->integrate(in, 240000);
    if (useMk) markers_.update(mk, pose_);
    lastInt_ = t; intPose_ = pose_;
    tInt += nowSec() - i0;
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
    { const double m0 = nowSec(); live_.update(*vol_, 0.9f, 1000); tMesh += nowSec() - m0; }
    tr_ = Track::Good; goodRun_ = 2; bad_ = 0; fitness_ = 1; needReloc_ = false;
    return;
  }
  if (tf.valid < minValid) {
    bad_++; goodRun_ = 0; fitness_ = 0;
    hint_ = "Zu wenig Messpunkte – Abstand prüfen";
    if (bad_ > 4 && t - tGood_ > 0.5) { if (tr_ != Track::Lost) tLost_ = t; tr_ = Track::Lost; } else tr_ = Track::Weak;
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
    if (goodRun_ >= 2 && !(r.weakest < 0.0006f && !photo && !useMk && r.fitness < 0.9f)) {
      // Bei 30 Bildern/s sind aufeinanderfolgende Bilder fast gleich: ins Modell kommt ein Bild, wenn sich die Lage merklich
      // geändert hat (Neues im Bild) oder seit dem letzten 80 ms vergangen sind. Das spart den grössten Einzelposten der Rechenzeit.
      const Pose d = intPose_.inverse() * pose_;
      const bool moved = rotAngle(d.linear()) > 0.012f || (pose_ * Vec3f(0, 0, zref) - intPose_ * Vec3f(0, 0, zref)).norm() > 0.012f * zref;
      if (moved || goodRun_ == 2 || t - lastInt_ > 0.08 || t < lastInt_) integrate(weak ? 0.4f : 1.f);
    }
    if (goodRun_ == 1) tr_ = Track::Weak;
  } else {
    bad_++; fitness_ = r.converged ? r.fitness : 0;
    // verloren erst nach fünf Bildern und einer halben Sekunde ohne Treffer (bei 30 Bildern/s wären fünf Bilder nur 0,17 s)
    if (tr_ != Track::Lost) { tr_ = Track::Weak; if (bad_ > 4 && t - tGood_ > 0.5) { tr_ = Track::Lost; tLost_ = t; relocIdx_ = 0; LOGW("scan", "Position verloren (Fitness %.2f, Überlappung %.2f, RMS %.2f)", r.fitness, r.overlap, r.rmse); } }
    goodRun_ = 0;
    if (hint_.empty()) hint_ = tr_ == Track::Lost ? "Zurück zu einer bereits gescannten Stelle" : "Langsamer bewegen";
  }
  // Live-Netz: so viele Kacheln, wie die Zeit erlaubt
  double now = nowSec();
  if (tr_ != Track::Lost && now - lastMesh_ > 0.066) { live_.update(*vol_, 1.6f, procMs_ < 30 ? 48 : 20); lastMesh_ = nowSec(); tMesh += lastMesh_ - now; }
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
  std::vector<Keyframe> k;
  { std::lock_guard<std::mutex> s(stMu_); for (auto& f : kfs_) if (f.bytes) k.push_back(f); }
  writer_->flush();
  writeScanJson(scanDir_, m, r, law_, k);
  lastSave_ = nowSec();
}
Json ScannerSession::scanStop(bool keep) {
  if (st_ != St::Scanning && st_ != St::Paused) { if (keep) throw Error("Es läuft kein Scan"); return ok(); }
  if (st_ == St::Scanning) logPerf(keep ? "Scan beendet" : "Scan verworfen");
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
    if (rigTrack_.w == rigLive_.w) depthNormals(zl, rigTrack_, nr); else { halveDepth(zl, zt); depthNormals(zt, rigTrack_, nr); }
    IntegrateInput in; in.z = &zl; in.n = &nr; in.cam = &rigLive_; in.worldFromCam = k.pose; in.weight = 4; in.maxWeight = 160;
    ImageU8 h;
    if (!fd.jpeg.empty() && rigLive_.hasColor && !(h = decodeColor(rigLive_, fd.jpeg.data(), fd.jpeg.size(), 3, 2)).empty()) { registerColor(zl, rigLive_, h, reg); in.rgb = &reg; }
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
    // liefert die gewählte Tiefenquelle nichts, auf die andere umschalten (nur ohne laufenden Scan, nur bei „auto“).
    // Stereo: nur wenn die beiden Bilder trotz sichtbarem Muster in keiner Lage zusammenpassen – steht das Objekt bloss
    // ausserhalb des Messbereichs, hilft ein Wechsel nicht (dann erscheint der Hinweis „zu nah / zu weit“).
    if (s == St::Preview && streaming_ && cfg_.depthSource == "auto" && fallback_ < 2) {
      double run = now - streamT0_, dry = now - std::max(tDepthOk_.load(), streamT0_);
      auto ds = d->stats(StreamId::Depth), is = d->stats(StreamId::Ir);
      bool noFrames = run > 3.5 && (ds.frames == 0 || (stereo_ && is.frames == 0));
      bool noDepth = stereo_ ? dry > 8 && noMatch_ : dry > 6 && irP98_ > 70 && irMean_ > 4;
      std::string other = stereo_ ? "chip" : "stereo";
      std::string range = prof_.range;
      bool can = d->hasMode(range, stereo_ ? "Default" : "Binocular") || d->hasMode("", stereo_ ? "Default" : "Binocular");
      if ((noFrames || noDepth) && can) {
        std::unique_lock<std::mutex> l(opMu_, std::try_to_lock);
        if (l.owns_lock() && st_ == St::Preview && streaming_) {
          fallback_++;
          LOGW("scan", "Tiefenquelle %s liefert %s – wechsle zu %s", stereo_ ? "stereo" : "chip", noFrames ? "keine Bilder" : "keine Tiefe", other.c_str());
          { std::lock_guard<std::mutex> q(prefMu_); preferred_ = other; }
          try { stopStreams(); startStreams(); } catch (const std::exception& e) { LOGE("scan", "%s", e.what()); }
        }
      }
    }
    if (s == St::Preview && streaming_ && covMax_ > 0.05f && cfg_.depthSource == "auto") {
      std::string cur = stereo_ ? "stereo" : "chip";
      static thread_local std::string saved;
      if (saved != cur && !work_.empty()) {
        std::unique_lock<std::mutex> l(opMu_, std::try_to_lock);
        if (l.owns_lock()) { saved = cur; { std::lock_guard<std::mutex> q(prefMu_); preferred_ = cur; } saveScannerJson(); }
      }
    }
    // Zeitabstand der Bildpaare (Stereo) ins Protokoll
    if (stereo_ && streaming_ && now - pairStatT_ > 10) {
      pairStatT_ = now;
      std::lock_guard<std::mutex> l(frMu_);
      if (pairN_ + pairMiss_ > 0) LOGI("scan", "Bildpaare: %ld, Zeitabstand im Mittel %.1f ms, höchstens %.1f ms, Taktdifferenz %.0f, ohne Partner %ld", pairN_, pairN_ ? 1e3 * pairDtSum_ / pairN_ : 0., 1e3 * pairDtMax_, pairN_ ? pairPtsSum_ / pairN_ : 0., pairMiss_);
      pairDtSum_ = pairDtMax_ = pairPtsSum_ = 0; pairN_ = pairMiss_ = 0;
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
  j["fpsTrack"] = streaming_ ? fpsTrack_ : 0.f; j["fpsCap"] = rateCap(); j["thermal"] = thermal_.load(); j["procMs"] = procMs_; j["fpsScan"] = fpsScan_.load(); j["procMsScan"] = procScan_.load();
  { Json ps = Json::array(); for (auto& v : stage_) ps.push((double)std::lround(v.load() * 10) / 10); j["procStages"] = ps; } j["dropped"] = dropped_; j["mbps"] = mbps_;
  j["distance"] = centerZ_; j["distanceState"] = distState_; j["rangeMin"] = prof_.optMin; j["rangeMax"] = prof_.optMax;
  if (s == St::Preview || s == St::Scanning) { std::string h = depthHint(); if (!h.empty()) j["depthHint"] = h; }
  static const char* tn[] = {"none", "good", "weak", "lost"};
  j["tracking"] = tn[(int)tr_.load()]; j["fitness"] = fitness_;
  j["voxel"] = prof_.liveVoxel; j["finalVoxel"] = prof_.finalVoxel; j["markers"] = markersSeen_; j["coverage"] = coverage_;
  j["depthSource"] = stereo_ ? "stereo" : "chip"; j["mode"] = d ? d->currentMode() : "";
  if (stereo_) { j["stereoLayout"] = pair_.sign + 2 * pair_.flipOther; j["stereoConfirmed"] = pair_.known; j["stereoRows"] = pair_.dy; } j["imu"] = d && d->imuActive(); j["gyro"] = gyro_.ready();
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
  std::string th = hint;
  if (th.empty() && s == St::Scanning && thermal_ >= 2 && rateCap() < fpsCfg_) th = "Handy ist warm – Bildrate vorübergehend auf " + std::to_string(rateCap()) + " Bilder/s gesenkt";
  if (!th.empty() && s == St::Scanning) j["trackHint"] = th;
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
  // Stereo: beim Kalibrieren wird jedes Bild dicht gerechnet (raw liegt auf dem Speicherraster) und so ausgewertet wie bisher
  const bool dense = stereo_ && liveDiv_ == 2;
  const RigModel& cam = dense ? rigStore_ : rigLive_;
  ImageU8 g = decodeColor(cam, b.color->data.data(), b.color->size, 1, 1);
  if (g.empty()) return;
  ImageF z; downsampleDepth(raw, lawBase_, dense ? 1 : liveDiv_, z);
  ImageU8 dummy(8, 8, 3), reg; Image<Vec2f> uv;
  registerColor(z, cam, dummy, reg, &uv);
  std::string why; std::vector<Marker2D> seen;
  auto v = analyseBoard(z, cam, uv, g, (float)g.w / cam.cw, &why, &seen);
  std::lock_guard<std::mutex> l(boardMu_);
  auto& B = board_;
  B.seen.clear(); for (size_t i = 0; i < seen.size() && i < 250; i++) B.seen.push_back({seen[i].u / cam.cw, seen[i].v / cam.ch});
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
  auto put = [&](const std::string& n, const void* d, size_t k) { writeFile(dir + "/" + n, d, k); bool have = false; for (size_t i = 0; i < files.size(); i++) have = have || files[i].s() == dir + "/" + n; if (!have) files.push(dir + "/" + n); };
  if (!rawDesc_.empty()) put("usb_descriptors.bin", rawDesc_.data(), rawDesc_.size());
  std::string txt;
  char line[400];
  auto d = dev();
  auto props = [&](OrbbecXu* x) {
    for (uint32_t id : {(uint32_t)PropIrMirror, (uint32_t)PropIrRightMirror}) { auto v = x->getProp(id); snprintf(line, sizeof line, "Eigenschaft %u = %s\n", id, v ? std::to_string(v->cur).c_str() : "nicht lesbar"); txt += line; }
  };
  if (d) {
    txt += d->desc().summary() + "\n";
    txt += "Firmware " + d->version().firmware + " Hardware " + d->version().hardware + " Chip " + d->version().depthChip + " Name " + d->version().name + "\n";
    for (auto& m : d->modes()) { snprintf(line, sizeof line, "Betriebsart %s (Option 0x%02x)%s\n", m.name.c_str(), m.option, m.name == d->currentMode() ? " (aktiv)" : ""); txt += line; }
    for (auto& c : d->controls()) txt += "Regler " + c.key + " = " + std::to_string(c.value) + " (" + std::to_string(c.min) + ".." + std::to_string(c.max) + ")\n";
    for (int i = 0; i < 3; i++) { auto s = d->stats((StreamId)i); txt += "Strom " + std::to_string(i) + ": Bilder " + std::to_string(s.frames) + " fehlerhaft " + std::to_string(s.bad) + " USB-Fehler " + std::to_string(s.urbErrors) + " fps " + std::to_string(s.fps) + "\n"; }
    if (auto* x = d->xu()) { props(x); for (uint32_t id : {ListDepthCalib, ListCameraParams, ListD2C, ListModes}) if (auto v = x->readList(id)) put("list_" + std::to_string(id) + ".bin", v->data(), v->size()); }
  }
  txt += "Modell " + rigRaw_.toJson() + "\nStatus " + status().dump() + "\n";
  { std::lock_guard<std::mutex> l(frMu_);
    snprintf(line, sizeof line, "Bildpaare: %ld, Zeitabstand im Mittel %.2f ms, höchstens %.2f ms, ohne Partner %ld\n", pairN_, pairN_ ? 1e3 * pairDtSum_ / pairN_ : 0., 1e3 * pairDtMax_, pairMiss_); txt += line; }
  FramePtr f[3];
  { std::lock_guard<std::mutex> l(frMu_); for (int i = 0; i < 3; i++) f[i] = lastRaw_[i]; }
  const char* n[3] = {"strom1", "strom3", "strom5"};
  auto fileName = [&](const std::string& tag, int i, const usb::Frame& fr) { return tag + n[i] + "_" + fmtName(fr.fmt) + "_" + std::to_string(fr.w) + "x" + std::to_string(fr.h) + (fr.fmt == Fmt::Mjpg ? ".jpg" : ".raw"); };
  for (int i = 0; i < 3; i++) if (f[i]) put(fileName("aktuell_", i, *f[i]), f[i]->data.data(), f[i]->size);
  auto report = [&] { std::string t = txt + "\nProtokoll:\n"; uint64_t next = 0; for (auto& s : logLines(0, &next)) t += s + "\n"; put("bericht.txt", t.data(), t.size()); };
  report();

  // Messreihe: jede Betriebsart einmal einschalten, ihre Werksdaten lesen und ein gleichzeitig aufgenommenes Rohbild je Kamera sichern.
  // Damit lässt sich die Zuordnung der Kameras ohne das Gerät nachrechnen. Nur ohne laufenden Scan.
  if (d && !d->gone() && d->xu() && st_ != St::Scanning && st_ != St::Paused && !boardOn_) {
    const bool was = streaming_;
    const St stBefore = st_;
    stopStreams();
    auto* x = d->xu();
    const bool u3 = d->usb3();
    const auto& vs = d->desc().vss;
    auto pick = [&](size_t i, std::initializer_list<Fmt> fm, std::initializer_list<std::pair<int, int>> sizes, int r) {
      if (i < vs.size()) for (auto& z : sizes) { auto c = UvcStream::choose(vs[i], fm, z.first, z.second, r); if (c.fmt != Fmt::Unknown) return c; }
      return StreamConfig{};
    };
    const char* ranges[2] = {"Close_range", "Long_range"}; const char* kinds[2] = {"Binocular", "Default"};
    for (int ki = 0; ki < 2; ki++) for (int ri = 0; ri < 2; ri++) {
      const std::string range = ranges[ri], kind = kinds[ki];
      if (d->gone()) break;
      if (!d->hasMode(range, kind)) continue;
      const std::string tag = std::string(ri ? "fern_" : "nah_") + (ki ? "chip_" : "stereo_");
      txt += "\n== " + range + " / " + kind + "\n";
      try {
        if (d->selectMode(range, kind)) usleep(200000);          // false = war schon aktiv; abgelehnt = Ausnahme
        txt += "aktiv: " + d->currentMode() + "\n";
        if (d->currentMode().find(range) == std::string::npos || d->currentMode().find(kind) == std::string::npos) txt += "Achtung: Der Scanner meldet eine andere Betriebsart als gewählt\n";
        props(x);
        for (uint32_t id : {ListDepthCalib, ListCameraParams, ListD2C}) {
          auto v = x->readList(id);
          if (v) put(tag + "list_" + std::to_string(id) + ".bin", v->data(), v->size()); else { txt += "Liste " + std::to_string(id) + " nicht lesbar\n"; }
        }
        FactoryCalib fc = d->readCalibration();
        for (auto& c : fc.depth) { snprintf(line, sizeof line, "Tiefengesetz: Basis %.4f, z0 %.4f, Brennweite %.4f, Einheit %.4f, Versatz %.2f, ungültig %d\n", c.baseline, c.z0, c.focal, c.unit, c.dispOffset, c.invalidDisp); txt += line; }
        StreamPlan p;
        const int fps = u3 ? 15 : 10;
        if (!ki) {
          if (u3) { p.depth = pick(0, {Fmt::Grey}, {{1280, 800}, {640, 400}}, fps); p.ir = pick(1, {Fmt::Grey}, {{1280, 800}, {640, 400}}, fps); }
          else { p.depth = pick(0, {Fmt::Grey}, {{640, 400}, {1280, 800}}, fps); p.ir = pick(1, {Fmt::Grey}, {{640, 400}, {1280, 800}}, fps); }
        } else {
          if (u3) p.depth = pick(0, {Fmt::Y14, Fmt::Y10, Fmt::Y16}, {{1280, 800}, {640, 400}}, fps); else p.depth = pick(0, {Fmt::Y14, Fmt::Y10, Fmt::Y16}, {{640, 400}, {1280, 800}}, fps);
          p.ir = pick(1, {Fmt::Grey}, {{640, 400}, {1280, 800}}, u3 ? fps : 5);
        }
        p.color = pick(2, {Fmt::Mjpg}, {{1280, 720}, {1920, 1080}, {640, 360}}, u3 ? fps : 10);
        if (p.depth.fmt == Fmt::Unknown || p.ir.fmt == Fmt::Unknown) { txt += "Kein passendes Bildformat\n"; continue; }
        std::mutex mu; std::deque<FramePtr> q[3]; int cnt[3] = {};
        d->start(p, [&](StreamId si, FramePtr fr) { std::lock_guard<std::mutex> l(mu); auto& v = q[(int)si]; cnt[(int)si]++; v.push_back(std::move(fr)); if (v.size() > 5) v.pop_front(); });
        // einige Bilder abwarten (die ersten sind oft noch dunkel), höchstens 4 s
        const double t0 = nowSec();
        for (;;) {
          usleep(50000);
          std::lock_guard<std::mutex> l(mu);
          const double el = nowSec() - t0;
          if (d->gone() || el > 4 || (el > 1.3 && cnt[0] >= 8 && cnt[1] >= 8 && (p.color.fmt == Fmt::Unknown || cnt[2] >= 3))) break;
        }
        d->stop();
        FramePtr A, B, C;      // A = Schnittstelle 1, B = Schnittstelle 3, C = Farbe
        { std::lock_guard<std::mutex> l(mu);
          double best = 1e9;
          for (auto& a : q[0]) for (auto& b2 : q[1]) { double dt = std::fabs(a->t - b2->t) - 1e-3 * (a->t - t0); if (dt < best) { best = dt; A = a; B = b2; } }
          if (!A && !q[0].empty()) A = q[0].back();
          if (!B && !q[1].empty()) B = q[1].back();
          double bc = 1e9; const double tr = B ? B->t : A ? A->t : 0;
          for (auto& c : q[2]) if (std::fabs(c->t - tr) < bc) { bc = std::fabs(c->t - tr); C = c; }
          snprintf(line, sizeof line, "Bilder in %.1f s: Schnittstelle 1 %d, Schnittstelle 3 %d, Farbe %d\n", nowSec() - t0, cnt[0], cnt[1], cnt[2]); txt += line;
        }
        FramePtr fr3[3] = {A, B, C};
        for (int i = 0; i < 3; i++) if (fr3[i]) {
          put(fileName(tag, i, *fr3[i]), fr3[i]->data.data(), fr3[i]->size);
          snprintf(line, sizeof line, "%s: %s %dx%d, %zu Bytes, Zeit %.4f s, Gerätezeit %u, Nummer %llu\n", n[i], fmtName(fr3[i]->fmt), fr3[i]->w, fr3[i]->h, fr3[i]->size, fr3[i]->t - t0, fr3[i]->pts, (unsigned long long)fr3[i]->seq); txt += line;
        } else { txt += std::string(n[i]) + ": kein Bild\n"; }
        if (!A || !B) continue;
        if (!ki) {
          // Schnellprobe aller vier Lagen der beiden Infrarotbilder
          if (A->w == B->w && A->h == B->h && (size_t)A->w * A->h <= A->size && (size_t)B->w * B->h <= B->size) {
            RigModel rg = stereoRig(buildRig(fc, B->w, B->h, p.color.w, p.color.h, true));
            snprintf(line, sizeof line, "Modell: Datensatz %d, f %.3f, cx %.3f, cy %.3f, bf %.1f, Versatz %.2f\n", rg.record, rg.fx, rg.cx, rg.cy, rg.baselineFocal, rg.dispOffset); txt += line;
            ImageU8 a, b, bfl; flipGrey(B->data.data(), B->w, B->h, a, false); flipGrey(A->data.data(), A->w, A->h, b, false); flipGrey(A->data.data(), A->w, A->h, bfl, true);
            const float zMin = ri ? 150 : 90, zMax = ri ? 1500 : 600;
            for (int i = 0; i < 4; i++) {
              StereoProbe r = probeStereo(a, (i & 2) ? bfl : b, rg, zMin, zMax, !(i & 1), true);
              snprintf(line, sizeof line, "Lage %d: %d Treffer (%d eindeutig) von %d, Abstand %.0f mm, davor %.0f %%, dahinter %.0f %%, Zeilenversatz %.2f px (Streuung %.2f, %d Messungen)\n", i, r.matched, r.decisive, r.candidates, r.zMedian,
                       100 * r.tooNear, 100 * r.tooFar, r.rowOffset, r.rowSpread, r.rowSamples);
              txt += line;
            }
          }
        } else {
          ImageU16 raw; int valid = decodeChipDepth(*A, raw, false);
          std::vector<uint16_t> v; for (int y = 0; y < raw.h; y += 2) for (int xx = 0; xx < raw.w; xx += 2) if (raw.at(xx, y)) v.push_back(raw.at(xx, y));
          uint16_t med = 0; if (!v.empty()) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); med = v[v.size() / 2]; }
          snprintf(line, sizeof line, "Chip-Tiefe: %d gültige Werte (%.1f %%), Rohwert im Mittel %u\n", valid, raw.w ? 100. * valid / (raw.w * raw.h) : 0., med); txt += line;
        }
      } catch (const std::exception& e) {
        txt += std::string("Fehler: ") + e.what() + "\n";
        try { d->stop(); } catch (...) {}
      }
      report();
    }
    // weitere Tabellen des Geräts (nur lesend), zuletzt – falls das Gerät sie nicht kennt, sind die Aufnahmen schon gesichert
    if (!d->gone()) {
      txt += "\n== Weitere Tabellen\n";
      for (uint32_t id : {4035u, (uint32_t)ListImuCalib, (uint32_t)ListRectify, (uint32_t)ListDualCamera0, (uint32_t)ListDualCamera1, (uint32_t)ListDualCamera2, (uint32_t)ListIrTransform, (uint32_t)ListModesV2}) {
        int stc = 0; auto v = x->readRaw(id, &stc);
        snprintf(line, sizeof line, "Tabelle %u: %s\n", id, v ? (std::to_string(v->size()) + " Bytes").c_str() : ("nicht lesbar (Status " + std::to_string(stc) + ")").c_str()); txt += line;
        if (v && !v->empty()) put("tabelle_" + std::to_string(id) + ".bin", v->data(), v->size());
        if (d->gone()) break;
      }
      report();
    }
    // zurück in den vorherigen Betrieb
    try {
      if (was && !d->gone()) { startStreams(); st_ = stBefore == St::Preview ? St::Preview : st_.load(); }
    } catch (const std::exception& e) { txt += std::string("Neustart der Kameras fehlgeschlagen: ") + e.what() + "\n"; LOGW("scan", "Diagnose: Neustart der Kameras fehlgeschlagen: %s", e.what()); }
  }
  report();
  Json r = Json::object(); r["files"] = files;
  return r;
}
}  // namespace scany

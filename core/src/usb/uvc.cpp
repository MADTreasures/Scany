#include "usb/uvc.h"

#include <time.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>

#include "base/log.h"
#include "base/types.h"

namespace scany::usb {
void freeTransferImpl(Transfer* t);

double nowSec() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}
double DeviceClock::map(uint64_t ticks, double arrival) {
  if (wrap_) {
    ticks &= 0xffffffffu;
    if (have_ && ticks < last_ && last_ - ticks > (1ull << 31)) high_ += 1ull << 32;
    last_ = ticks;
  }
  have_ = true;
  double dev = (double)(ticks + high_) / hz_, off = arrival - dev;
  if (!off_.empty() && std::fabs(off - *std::min_element(off_.begin(), off_.end())) > 0.5) off_.clear();
  off_.push_back(off);
  if (off_.size() > 90) off_.pop_front();
  return dev + *std::min_element(off_.begin(), off_.end());
}

namespace {
uint32_t rd32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
void wr32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
constexpr int kInFlight = 1 << 20;       // Bytes, die pro Strom ständig angefordert sind (weniger -> beschädigte Zeilen)
constexpr int kUrbBudget = 4 << 20;      // usbfs erlaubt insgesamt nur 16 MB
}  // namespace

UvcStream::UvcStream(Transport& t, const DeviceDesc& d, int vsIface, std::string tag) : t_(t), d_(d), tag_(std::move(tag)) {
  auto* v = d.vs(vsIface);
  if (!v) throw Error("Videoschnittstelle " + std::to_string(vsIface) + " fehlt");
  vs_ = *v;
}
UvcStream::~UvcStream() { for (auto& x : xfers_) freeTransferImpl(x.get()); }

StreamConfig UvcStream::choose(const VideoStreaming& vs, std::initializer_list<Fmt> prefs, int w, int h, int fps) {
  for (Fmt f : prefs)
    for (auto& m : vs.modes)
      if (m.fmt == f && m.w == w && m.h == h) return {f, w, h, fps};
  return {};
}

size_t UvcStream::expectedSize() const {
  size_t px = (size_t)cfg_.w * cfg_.h;
  switch (cfg_.fmt) {
    case Fmt::Grey: return px;
    case Fmt::Y10: return px * 10 / 8;
    case Fmt::Y14: return px * 14 / 8;
    case Fmt::Y16: case Fmt::Yuyv: return px * 2;
    default: return 0;
  }
}

void UvcStream::negotiate() {
  auto* vc = d_.vcOf(vs_.iface);
  int bcd = vc ? vc->bcdUvc : 0x0110;
  int len = bcd >= 0x0150 ? 48 : bcd >= 0x0110 ? 34 : 26;
  uint8_t pr[48] = {};
  pr[0] = 1;  // bmHint: Bildintervall festhalten
  pr[2] = (uint8_t)mode_.formatIndex;
  pr[3] = (uint8_t)mode_.frameIndex;
  wr32(pr + 4, interval_);
  int r = t_.control(0x21, 0x01, 0x0100, vs_.iface, pr, len, 1000);
  if (r < 0 && len != 26) r = t_.control(0x21, 0x01, 0x0100, vs_.iface, pr, len = 26, 1000);
  if (r < 0) throw Error(tag_ + ": Videoformat wird abgelehnt (" + strerror(-r) + ")");
  uint8_t got[48] = {};
  r = t_.control(0xA1, 0x81, 0x0100, vs_.iface, got, len, 1000);
  if (r < 26) throw Error(tag_ + ": keine Antwort auf Formatanfrage");
  len = r;
  r = t_.control(0x21, 0x01, 0x0200, vs_.iface, got, len, 1000);
  if (r < 0) throw Error(tag_ + ": Videostrom lässt sich nicht starten (" + strerror(-r) + ")");
  maxFrame_ = (int)rd32(got + 18);
  maxPayload_ = (int)rd32(got + 22);
  if (got[2] != mode_.formatIndex || got[3] != mode_.frameIndex)
    throw Error(tag_ + ": Gerät bietet ein anderes Videoformat an");
  LOGI("uvc", "%s: %s %dx%d, Intervall %u, Paket %d, Bild %d", tag_.c_str(), fmtName(cfg_.fmt), cfg_.w, cfg_.h, rd32(got + 4), maxPayload_, maxFrame_);
}

void UvcStream::start(StreamConfig cfg, Callback cb) {
  cfg_ = cfg;
  cb_ = std::move(cb);
  bool found = false;
  for (auto& m : vs_.modes)
    if (m.fmt == cfg.fmt && m.w == cfg.w && m.h == cfg.h) { mode_ = m; found = true; break; }
  if (!found) throw Error(tag_ + ": Format " + fmtName(cfg.fmt) + " " + std::to_string(cfg.w) + "x" + std::to_string(cfg.h) + " nicht vorhanden");
  // schnellste Rate, die nicht über dem Wunsch liegt; sonst die langsamste vorhandene
  uint32_t want = (uint32_t)(1e7 / std::max(1, cfg.fps)), best = 0, slow = 0;
  for (uint32_t iv : mode_.intervals) {
    if (iv + 2000 >= want && (!best || iv < best)) best = iv;
    slow = std::max(slow, iv);
  }
  interval_ = best ? best : slow;
  cfg_.fps = (int)(1e7 / interval_ + 0.5);
  negotiate();

  int mps = std::max(vs_.maxPacket, 512);
  if (maxPayload_ <= 0) maxPayload_ = 512 * 1024;
  int xfer = (maxPayload_ + mps - 1) / mps * mps;
  if (xfer > (2 << 20)) xfer = 64 * 1024;  // sehr große Pakete über mehrere URBs (feed() kann das)
  int n = std::max(16, (kInFlight + xfer - 1) / xfer);
  n = std::max(2, std::min(n, kUrbBudget / xfer));
  { std::lock_guard<std::mutex> l(mu_); st_ = {}; fpsT0_ = nowSec(); fpsN0_ = 0; }
  started_ = error_ = midPayload_ = skip_ = false;
  fid_ = -1;
  cur_.reset();
  running_ = true;
  for (int i = 0; i < n; i++) {
    auto x = std::make_unique<Transfer>();
    x->endpoint = vs_.endpoint;
    x->buf.resize(xfer);
    x->user = this;
    int e = t_.submit(x.get());
    if (e < 0) {
      if (i < 4) { xfers_.push_back(std::move(x)); beginStop(); throw Error(tag_ + ": USB-Anforderung abgelehnt (" + strerror(-e) + ")"); }
      LOGW("uvc", "%s: nur %d von %d URBs eingereiht (%s)", tag_.c_str(), i, n, strerror(-e));
      break;
    }
    outstanding_++;
    xfers_.push_back(std::move(x));
  }
}

void UvcStream::onComplete(Transfer* x) {
  double t = nowSec();
  if (x->status == 0 && x->actual > 0) {
    feed(x->buf.data(), x->actual, t);
  } else if (x->status != 0 && running_) {
    std::lock_guard<std::mutex> l(mu_);
    st_.urbErrors++;
    if (st_.urbErrors < 5) LOGW("uvc", "%s: URB-Fehler %d", tag_.c_str(), x->status);
    if (x->status == -EPIPE) t_.clearHalt(vs_.endpoint);
  }
  if (running_ && x->status != -ENODEV && x->status != -ESHUTDOWN && x->status != -ENOENT) {
    if (t_.submit(x) == 0) return;
  }
  outstanding_--;
}

FramePtr UvcStream::obtain() {
  for (auto& f : pool_) if (f.use_count() == 1) { f->size = 0; return f; }
  auto f = std::make_shared<Frame>();
  size_t cap = expectedSize();
  if (!cap) cap = std::max<size_t>(std::max<size_t>(mode_.maxBuf, maxFrame_ > 0 ? maxFrame_ : 0), (size_t)cfg_.w * cfg_.h);
  f->data.resize(std::min<size_t>(cap, 32u << 20) + 64 * 1024);
  f->size = 0;
  if (pool_.size() < 12) pool_.push_back(f);
  return f;
}

void UvcStream::finishFrame() {
  started_ = false;
  FramePtr f = std::move(cur_);
  bool err = error_;
  error_ = false;
  if (!f || !f->size) return;
  size_t want = expectedSize();
  bool ok = !err && (want ? f->size == want : f->size > 256 && f->data[0] == 0xFF && f->data[1] == 0xD8);
  double t = havePts_ ? clock_.map(pts_, tFirst_) : tFirst_;
  {
    std::lock_guard<std::mutex> l(mu_);
    seq_++;
    if (!ok) { st_.bad++; return; }
    st_.frames++;
    st_.bytes += f->size;
    double now = nowSec();
    st_.lastFrame = now;
    if (now - fpsT0_ >= 1.0) { st_.fps = (st_.frames - fpsN0_) / (now - fpsT0_); fpsT0_ = now; fpsN0_ = st_.frames; }
  }
  f->fmt = cfg_.fmt; f->w = cfg_.w; f->h = cfg_.h; f->t = t; f->pts = pts_; f->seq = seq_;
  if (cb_) cb_(std::move(f));
}

void UvcStream::feed(const uint8_t* p, int n, double tArr) {
  int off = 0;
  if (!midPayload_) {
    if (n < 2) return;
    int hl = p[0], info = p[1];
    if (hl < 2 || hl > n || hl > 64) { error_ = true; return; }
    int fid = info & 1;
    if (started_ && fid != fid_) finishFrame();  // EOF verpasst
    if (!started_) {
      // Gleiche FID wie das letzte Bild = Rest eines bereits abgeschlossenen Bildes
      if (fid == fid_) { skip_ = true; }
      else {
        skip_ = false;
        started_ = true;
        tFirst_ = tArr;
        cur_ = obtain();
        havePts_ = (info & 4) && hl >= 6;
        if (havePts_) pts_ = rd32(p + 2);
      }
    }
    if (!skip_) fid_ = fid;
    if (info & 0x40) error_ = true;
    savedInfo_ = info;
    payloadGot_ = 0;
    midPayload_ = true;
    off = hl;
  }
  int dl = n - off;
  if (!skip_ && cur_ && dl > 0) {
    if (cur_->size + dl <= cur_->data.size()) { memcpy(cur_->data.data() + cur_->size, p + off, dl); cur_->size += dl; }
    else error_ = true;
  }
  payloadGot_ += n;
  int mps = std::max(vs_.maxPacket, 512);
  int xfer = xfers_.empty() ? (maxPayload_ + mps - 1) / mps * mps : (int)xfers_[0]->buf.size();
  if (n < xfer || payloadGot_ >= maxPayload_) {  // Paketende
    midPayload_ = false;
    if (!skip_ && (savedInfo_ & 2) && started_) finishFrame();
    // nach einem Bildende gilt die gleiche FID als "bereits fertig"
  }
}

void UvcStream::configureForTest(StreamConfig c, int maxPayload, Callback cb) { cfg_ = c; maxPayload_ = maxPayload; cb_ = std::move(cb); fpsT0_ = nowSec(); }

void UvcStream::beginStop() {
  if (!running_.exchange(false)) return;
  for (auto& x : xfers_) t_.cancel(x.get());
}
void UvcStream::finishStop(bool alive) {
  if (alive) {
    int a = t_.clearHalt(vs_.endpoint), b = t_.setInterface(vs_.iface, 0);
    LOGI("uvc", "%s: gestoppt (Halt %d, Alt %d, offen %d)", tag_.c_str(), a, b, (int)outstanding_);
  }
  if (outstanding_ == 0) {
    for (auto& x : xfers_) freeTransferImpl(x.get());
    xfers_.clear();
  } else {
    // Der Kernel hält noch Verweise auf diese Puffer: absichtlich nicht freigeben.
    for (auto& x : xfers_) (void)x.release();
    xfers_.clear();
    outstanding_ = 0;
  }
  cur_.reset();
  std::lock_guard<std::mutex> l(mu_);
  st_.fps = 0;
}
StreamStats UvcStream::stats() const {
  std::lock_guard<std::mutex> l(mu_);
  StreamStats s = st_;
  if (nowSec() - s.lastFrame > 1.5) s.fps = 0;
  return s;
}
}  // namespace scany::usb

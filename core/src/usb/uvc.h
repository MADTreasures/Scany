// UVC-Bulk-Videostrom im Benutzerraum: Aushandlung (Probe/Commit), URB-Ring, Zusammensetzen der Bilder.
#pragma once
#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>

#include "usb/descriptors.h"
#include "usb/transport.h"
namespace scany::usb {

double nowSec();  // CLOCK_MONOTONIC in Sekunden

/// 32-Bit-Gerätezeit (Hz) -> Host-Zeit: kleinster Versatz (Ankunft - Gerätezeit) über ein gleitendes Fenster.
class DeviceClock {
 public:
  explicit DeviceClock(double hz = 1e6, bool wrap32 = true) : hz_(hz), wrap_(wrap32) {}
  double map(uint64_t ticks, double arrival);
 private:
  double hz_; bool wrap_;
  uint64_t last_ = 0, high_ = 0; bool have_ = false;
  std::deque<double> off_;
};

struct Frame {
  std::vector<uint8_t> data;
  size_t size = 0;
  Fmt fmt = Fmt::Unknown;
  int w = 0, h = 0;
  double t = 0;           // Aufnahmezeit (Host-Uhr, s)
  uint32_t pts = 0;
  uint64_t seq = 0;       // laufende Nummer (inkl. verworfener)
};
using FramePtr = std::shared_ptr<Frame>;

struct StreamConfig { Fmt fmt = Fmt::Unknown; int w = 0, h = 0; int fps = 0; };

struct StreamStats { uint64_t frames = 0, bad = 0, bytes = 0, urbErrors = 0; double fps = 0; double lastFrame = 0; };

class UvcStream {
 public:
  using Callback = std::function<void(FramePtr)>;
  UvcStream(Transport& t, const DeviceDesc& d, int vsIface, std::string tag);
  ~UvcStream();
  /// Handelt aus und reiht URBs ein. Wirft scany::Error. cfg.fps wird auf die nächstkleinere Rate gerundet, die das Gerät kennt.
  void start(StreamConfig cfg, Callback cb);
  void beginStop();                 // keine neuen URBs mehr, laufende abbrechen
  bool drained() const { return outstanding_ == 0; }
  void finishStop(bool deviceAlive); // Endpunkt zurücksetzen, Speicher freigeben
  void onComplete(Transfer* t);     // im Reaper-Thread
  bool active() const { return running_; }
  const StreamConfig& config() const { return cfg_; }
  StreamStats stats() const;
  const VideoStreaming& desc() const { return vs_; }
  /// Beste Betriebsart: Format aus prefs (in Reihenfolge), exakte Größe; {} wenn nicht vorhanden.
  static StreamConfig choose(const VideoStreaming& vs, std::initializer_list<Fmt> prefs, int w, int h, int fps);

  // --- für Tests direkt nutzbar ---
  void feed(const uint8_t* p, int n, double tArrival);
  void configureForTest(StreamConfig c, int maxPayload, Callback cb);

 private:
  void negotiate();
  void finishFrame();
  FramePtr obtain();
  size_t expectedSize() const;

  Transport& t_;
  const DeviceDesc& d_;
  VideoStreaming vs_;
  std::string tag_;
  StreamConfig cfg_;
  Callback cb_;
  FrameMode mode_{};
  uint32_t interval_ = 0;
  int maxPayload_ = 0, maxFrame_ = 0;
  std::vector<std::unique_ptr<Transfer>> xfers_;
  std::atomic<int> outstanding_{0};
  std::atomic<bool> running_{false};
  // Zusammensetzen
  FramePtr cur_;
  bool started_ = false, error_ = false, midPayload_ = false, skip_ = false;
  int fid_ = -1, payloadGot_ = 0, savedInfo_ = 0;
  double tFirst_ = 0;
  uint32_t pts_ = 0; bool havePts_ = false;
  uint64_t seq_ = 0;
  DeviceClock clock_;
  std::vector<FramePtr> pool_;
  mutable std::mutex mu_;
  StreamStats st_;
  double fpsT0_ = 0; uint64_t fpsN0_ = 0;
};
}  // namespace scany::usb

// Gerätesitzung: Erkennung, Betriebsart, Videoströme, Bewegungssensor, Tasten, Regler.
#pragma once
#include <atomic>
#include <functional>
#include <thread>

#include "base/types.h"
#include "usb/orbbec.h"
#include "usb/uvc.h"
namespace scany::usb {

struct Model { uint16_t pid; const char* name; float closeMin, closeMax, longMin, longMax; bool verified; };
const Model* findModel(uint16_t vid, uint16_t pid);

struct ImuSample { double t = 0; Vec3f gyro{0, 0, 0} /*rad/s*/, accel{0, 0, 0} /*m/s²*/; float temp = 0; };
struct ButtonEvent { int code = 0; int action = 0; uint32_t seq = 0; };

struct Control {
  enum Kind { CameraTerminal, ProcessingUnit, Property } kind = Property;
  std::string key, label;
  int iface = 0, unit = 0, sel = 0, size = 0;   // UVC
  uint32_t prop = 0;                            // Orbbec
  int min = 0, max = 0, step = 1, def = 0, value = 0;
};

struct FactoryCalib {
  std::string mode;
  std::vector<DepthCalib> depth;
  std::vector<CameraParam> cameras;
  std::vector<D2CProfile> profiles;
  bool valid() const { return !cameras.empty(); }
};

/// Depth = Videoschnittstelle 1: Tiefenbild des Chips bzw. im Stereo-Betrieb das zweite Infrarotbild („IR rechts“).
/// Ir = Videoschnittstelle 3: Infrarotbild der Bezugskamera („IR links“) – für sie gelten die Werks-Kameradaten.
enum class StreamId : int { Depth = 0, Ir = 1, Color = 2 /*Schnittstelle 5*/ };

struct StreamPlan { StreamConfig depth, ir, color; };

class Otter {
 public:
  using FrameCb = std::function<void(StreamId, FramePtr)>;
  using ImuCb = std::function<void(const ImuSample*, int)>;
  using ButtonCb = std::function<void(const ButtonEvent&)>;

  Otter(std::unique_ptr<Transport> t, DeviceDesc d);
  ~Otter();

  void identify();                         // Version, Betriebsarten, Regler lesen; wirft bei fehlender Antwort
  const DeviceDesc& desc() const { return d_; }
  const Model* model() const { return model_; }
  const DeviceVersion& version() const { return ver_; }
  const std::vector<DepthMode>& modes() const { return modes_; }
  std::string currentMode() const { return curMode_; }
  bool usb3() const { return d_.bcdUsb >= 0x0300; }

  /// Betriebsart nach Namensteilen wählen ("Close_range", "Default"/"Binocular"). Kein Strom darf laufen.
  /// true = umgeschaltet, false = war schon aktiv. Wirft, wenn es die Betriebsart nicht gibt.
  bool selectMode(const std::string& range, const std::string& kind);
  bool hasMode(const std::string& range, const std::string& kind) const;
  /// Gerät liefert in den „Binocular“-Betriebsarten zwei Infrarotbilder; die Tiefe rechnet dann die App (wie die Originalsoftware).
  bool hasBinocular() const { return hasMode("", "Binocular"); }
  /// Zuletzt gelesener Wert einer Eigenschaft (nur die bei identify() abgefragten); fehlt sie, def.
  int propValue(uint32_t id, int def = -1) const { auto it = props_.find(id); return it == props_.end() ? def : it->second.cur; }
  FactoryCalib readCalibration();

  void start(const StreamPlan& p, FrameCb f);
  void stop();
  bool streaming() const { return streaming_; }
  void startImu(ImuCb i, ButtonCb b);
  bool imuActive() const { return imuReports_ > 0; }

  std::vector<Control>& controls() { return ctl_; }
  Control* control(const std::string& key);
  bool setControl(const std::string& key, int value);     // begrenzt auf min..max
  int readControl(const std::string& key);
  int setProp(uint32_t id, int v) { return xu_ ? xu_->setProp(id, v) : 2; }
  bool propSupported(uint32_t id) const;
  void setLaser(bool on);
  void setRingLed(int state);                              // nur bei Änderung senden

  StreamStats stats(StreamId s) const;
  StreamConfig config(StreamId s) const;
  bool gone() const { return gone_; }
  uint64_t xuErrors() const { return xu_ ? xu_->errors() : 0; }
  OrbbecXu* xu() { return xu_.get(); }

 private:
  void loop();
  void onHid(const uint8_t* d, int n);
  bool uvcGet(uint8_t rq, int iface, int unit, int sel, int size, int* out);
  bool uvcSet(int iface, int unit, int sel, int size, int v);
  void probeControls();
  std::unique_ptr<Transport> t_;
  DeviceDesc d_;
  const Model* model_ = nullptr;
  std::unique_ptr<OrbbecXu> xu_;
  DeviceVersion ver_;
  std::vector<DepthMode> modes_;
  std::string curMode_;
  std::vector<Control> ctl_;
  std::map<uint32_t, PropValue> props_;
  std::unique_ptr<UvcStream> s_[3];
  std::vector<std::unique_ptr<Transfer>> hid_;
  std::atomic<int> hidOut_{0};
  std::thread th_;
  std::atomic<bool> run_{false}, gone_{false}, streaming_{false};
  std::atomic<uint64_t> imuReports_{0};
  FrameCb fcb_;
  ImuCb icb_;
  ButtonCb bcb_;
  DeviceClock imuClock_{1e6, false};
  float gyroScale_ = 1000.f / 32768 * 0.017453293f, accelScale_ = 9.80665f / 8192;
  uint32_t lastBtn_ = 0;
  int ring_ = -1;
  std::mutex opMu_;
  mutable std::mutex sMu_;      // schützt s_ gegen gleichzeitige Statistik-Abfragen
};
}  // namespace scany::usb

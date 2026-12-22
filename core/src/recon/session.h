// Scan-Sitzung: verbindet Gerät, Tiefenverarbeitung, Kameraverfolgung, Live-Modell und Ablage. Threadsicher.
#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <thread>

#include "recon/scan_store.h"
#include "recon/tracker.h"
#include "recon/tsdf.h"
#include "sensor/board_calib.h"
#include "sensor/markers.h"
#include "sensor/stereo.h"
#include "usb/otter.h"
namespace scany {

struct ScanConfig {
  std::string mode = "object", size = "medium", track = "geometry", accuracy = "high", depthSource = "auto";
  float voxel = 0;
  int fps = 30;
  bool color = true, turntable = false, removeBase = false;
  static ScanConfig fromJson(const Json& j, const ScanConfig& base);
  Json toJson() const;
};
struct ScanProfile { const char* range; float zMin, zMax, optMin, optMax, liveVoxel, finalVoxel; };
ScanProfile profileFor(const ScanConfig& c);

struct LiveView {            // für die 3D-Ansicht
  Pose pose = Pose::Identity();
  RigModel cam;
  std::vector<LiveVertex> frame;   // aktuelles Bild in Weltkoordinaten
  uint64_t no = 0;
  bool active = false, tracked = false, scanning = false;
  float zMin = 100, zMax = 400;
  std::vector<Vec3f> markers;
  float path = 0;
};

class ScannerSession {
 public:
  explicit ScannerSession(std::string workDir);
  ~ScannerSession();
  /// Öffnet das Gerät (blockiert bis ~2 s). Bei laufendem Scan wird nahtlos weitergemacht.
  void attach(std::unique_ptr<usb::Transport> t, usb::DeviceDesc d, std::vector<uint8_t> rawDesc = {});
  void detach();
  Json command(const std::string& cmd, const Json& a);
  Json status();
  /// kind 0 Farbe, 1 IR, 2 Tiefe -> RGBA in Zielgrösse; Rückgabe Bildnummer oder -1.
  int preview(int kind, uint32_t* rgba, int w, int h, int stridePx);
  const LiveMesh& liveMesh() const { return live_; }
  bool liveView(LiveView& v, uint64_t since);

 private:
  enum class St { Connecting, Ready, Starting, Preview, Scanning, Paused, Error };
  enum class Track { None, Good, Weak, Lost };
  struct Bundle { usb::FramePtr depth, ir, color; };
  struct StoreItem { size_t kf; Keyframe k; ImageU16 raw; usb::FramePtr color; uint64_t gen; };

  Json info();
  void configure(const Json& a);
  void startStreams();
  void stopStreams();
  void applyDefaults(usb::Otter& d);
  void scanStart(const std::string& dir);
  Json scanStop(bool keep);
  void rewind(int n);
  void setControl(const std::string& key, float v);
  Json calibratePlane();
  Json boardCommand(const std::string& c, const Json& a);
  Json boardStatus();
  void boardFrame(const ImageU16& raw, const Bundle& b);
  void loadCorrection();                  // unter cfgMu_
  std::string serial() const;
  Json diagDump(const std::string& dir);

  void onFrame(usb::StreamId s, usb::FramePtr f);
  void procLoop();
  void ctlLoop();
  void storeLoop();
  bool nextBundle(Bundle& b);
  void process(Bundle& b);
  void track(TrackFrame& tf, const ImageF& zl, const RigModel& liveCam, const Image<Vec3f>& nrm, const ImageU8& reg, const std::vector<Vec3f>& mk, double t, const Bundle& b);
  bool relocalise(const TrackFrame& tf, const std::vector<Vec3f>& mk, double t, TrackResult& out);
  Pose predict(double t, std::optional<Mat3f>& rot) const;
  void startGlobalSearch(const TrackFrame& tf);
  void autoExposure(const ImageU8& ir);
  void warn(const std::string& key, const std::string& text, double seconds);
  void saveJson(bool complete);
  std::shared_ptr<usb::Otter> dev() const { std::lock_guard<std::mutex> l(devPtrMu_); return dev_; }

  std::string work_;
  mutable std::mutex devPtrMu_;
  std::mutex opMu_;                       // Bedienbefehle nacheinander
  std::shared_ptr<usb::Otter> dev_;
  std::vector<uint8_t> rawDesc_;
  std::atomic<St> st_{St::Connecting};
  std::string error_;
  ScanConfig cfg_;
  ScanProfile prof_{};
  bool stereo_ = false;                   // aktive Tiefenquelle
  std::string preferred_;                 // gemerkte funktionierende Quelle
  std::atomic<int> mirror_{-1};                       // -1 automatisch, 0 aus, 1 ein
  std::atomic<bool> streaming_{false}, run_{true};
  double streamT0_ = 0;
  int fallback_ = 0;                      // schon versuchte Umschaltungen
  std::atomic<bool> wantSwitch_{false};

  // eingehende Bilder
  std::mutex frMu_;
  std::condition_variable frCv_;
  std::deque<usb::FramePtr> qd_, qi_, qc_;
  uint64_t dropped_ = 0;
  std::atomic<uint64_t> streamGen_{0};

  // Kalibrierung/Modelle (cfgMu_: Verarbeitung hält es je Bild, startStreams beim Ändern). Reihenfolge: opMu_ > cfgMu_ > volMu_ > stMu_/uiMu_/frMu_
  std::mutex cfgMu_;
  RigModel rigRaw_, rigStore_, rigLive_, rigTrack_;
  DepthLaw law_;
  int liveDiv_ = 1;
  usb::FactoryCalib factory_;
  StereoMatcher matcher_;

  // Scan
  mutable std::mutex volMu_;
  std::unique_ptr<TsdfVolume> vol_;
  LiveMesh live_;
  std::unique_ptr<ScanWriter> writer_;
  std::vector<Keyframe> kfs_;
  MarkerMap markers_;
  GyroAid gyro_;
  std::string scanDir_;
  Pose pose_ = Pose::Identity(), prevPose_ = Pose::Identity(), lastGood_ = Pose::Identity();
  double tPose_ = 0, tPrev_ = 0, tGood_ = 0, tLost_ = 0;
  std::atomic<Track> tr_{Track::None};
  int bad_ = 0, goodRun_ = 0, relocIdx_ = 0;
  uint64_t framesIn_ = 0;
  float fitness_ = 0, speed_ = 0, spin_ = 0, weakest_ = 1, zCut_ = 0;
  std::string hint_;
  bool needReloc_ = false;
  ModelView mv_;
  double lastMesh_ = 0;
  std::thread search_;
  std::atomic<bool> searching_{false};
  std::optional<Pose> found_;
  std::mutex foundMu_;
  double lastSearch_ = 0;

  // Ablage
  std::mutex stMu_;
  std::condition_variable stCv_;
  std::deque<StoreItem> store_;
  bool storing_ = false;
  std::string storeError_;
  uint64_t storeGen_ = 0;
  double lastSave_ = 0;

  // Anzeige
  std::mutex uiMu_;
  ImageU8 pvColor_, pvIr_;
  ImageF pvDepth_;
  std::atomic<int> pvNo_[3]{};
  LiveView lv_;
  float centerZ_ = 0, coverage_ = 0, fpsTrack_ = 0, procMs_ = 0;
  int distState_ = 0, markersSeen_ = 0;
  std::map<int, uint32_t> buttons_;
  std::map<std::string, std::pair<std::string, double>> warn_;
  uint64_t mbBytes_ = 0; double mbT_ = 0; float mbps_ = 0;

  // Belichtung
  std::atomic<bool> irAuto_{true};
  std::atomic<int> aeExp_{0}, aeGain_{0};   // gewünschte Werte (0 = keine Änderung)
  double lastAe_ = 0;
  float irP98_ = 0, irMean_ = 0;
  ImageU8 lastIr_;
  float covMax_ = 0;
  std::atomic<int> led_{-1};
  int lastBundleSeq_ = 0;
  usb::FramePtr lastRaw_[3];

  // Kalibrierung mit der Punkteplatte. corr_/lawBase_ unter cfgMu_, der Rest unter boardMu_ (cfgMu_ > boardMu_)
  struct Board {
    std::vector<BoardView> views;
    size_t step = 0; int have = 0;
    std::string hint; bool good = false;
    float distance = 0, tilt = 0; int dots = 0;
    std::vector<Vec2f> seen;
    std::optional<BoardView> last; double lastT = 0, tLook = 0;
    std::optional<BoardResult> result;
  };
  DepthLaw lawBase_;
  DepthCorrection corr_;
  std::atomic<bool> boardOn_{false};
  std::mutex boardMu_;
  Board board_;

  std::thread proc_, ctl_, storeTh_;
};
}  // namespace scany

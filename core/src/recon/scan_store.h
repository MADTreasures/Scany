// Ablage der Schlüsselbilder auf dem Gerät: frames.bin (Tiefe verlustfrei, Farbe als JPEG) + scan.json.
#pragma once
#include <cstdio>
#include <mutex>

#include "base/json.h"
#include "sensor/camera.h"
namespace scany {

struct Keyframe {
  double t = 0;
  Pose pose = Pose::Identity();        // Welt <- Kamera
  float fitness = 0, sharp = 1;
  float centerZ = 0;
  std::vector<Vec3f> markers;          // Kamerasystem
  uint64_t offset = 0;                 // Lage in frames.bin
  uint32_t bytes = 0;
};
struct FrameData { ImageU16 raw; std::vector<uint8_t> jpeg; };

std::vector<uint8_t> packDepth(const ImageU16& d);
bool unpackDepth(const uint8_t* p, size_t n, ImageU16& out);

class ScanWriter {
 public:
  ScanWriter(const std::string& dir);           // legt frames.bin neu an
  ~ScanWriter();
  /// Schreibt das Bild und trägt offset/bytes in k ein.
  void write(Keyframe& k, const std::vector<uint8_t>& packedDepth, const std::vector<uint8_t>& jpeg);
  void truncate(uint64_t bytes);
  void flush();
  uint64_t size() const { return size_; }
  const std::string& dir() const { return dir_; }
 private:
  std::string dir_;
  FILE* f_ = nullptr;
  uint64_t size_ = 0;
};
class ScanReader {
 public:
  explicit ScanReader(const std::string& dir);   // liest scan.json; stellt nach einem Absturz aus frames.bin wieder her
  explicit ScanReader(const std::string& framesFile, int);
  ~ScanReader();
  bool read(const Keyframe& k, FrameData& out, bool depth = true, bool color = true) const;   // threadsicher
  Json meta;                                     // Inhalt von scan.json (ohne Bilder)
  RigModel rig;
  DepthLaw law;
  std::vector<Keyframe> frames;
 private:
  int fd_ = -1;
};
/// meta: Einstellungen; rig/law/frames werden ergänzt. Schreibt atomar.
void writeScanJson(const std::string& dir, Json meta, const RigModel& rig, const DepthLaw& law, const std::vector<Keyframe>& frames);
Json poseJson(const Pose& p);
Pose poseFromJson(const Json& j);
}  // namespace scany

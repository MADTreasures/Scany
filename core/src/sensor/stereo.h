// Aktives Stereo: Disparität aus zwei rektifizierten IR-Bildern mit Punktmuster (ZNCC + Links/Rechts-Prüfung + Subpixel).
#pragma once
#include "sensor/camera.h"
#include "sensor/depth.h"
namespace scany {
struct StereoOptions { float zMin = 100, zMax = 1200; float minScore = 0.62f; float uniqueness = 0.02f; int window = 9 /*Verfeinerung*/;
  int step = 1;         // 1 = volle Auflösung, 2 = jedes zweite Pixel (Live-Betrieb); Modell dazu: strided()
  int iterations = 2;   // Subpixel-Verfeinerung
  bool usePrior = false; // Suchbereich je Bildband aus dem vorigen Bild ableiten (Videofolge)
};
/// Kameramodell für jedes step-te Pixel.
RigModel strided(const RigModel& m, int step);
class StereoMatcher {
 public:
  /// ref/other: Rohbilder gleicher Grösse (Werkssystem). Disparität = x(ref) - x(other).
  /// out: Festkomma-Disparität (kStereoFix) im Referenzbild, 0 = ungültig; Gesetz: stereoLaw(). coverage = gültiger Anteil.
  void compute(const ImageU8& ref, const ImageU8& other, const RigModel& m, const StereoOptions& o, ImageU16& out);
  float coverage() const { return coverage_; }
  float meanScore() const { return meanScore_; }
 private:
  ImageU8 a2_, b2_;
  ImageF ia_, ib_;           // 1/Standardabweichung (halb)
  Image<int32_t> sa_, sb_;
  ImageF best_, bestR_;
  Image<int32_t> disp_, dispR_;
  ImageF full0_;
  std::vector<int> priorLo_, priorHi_;   // je Zeilenband, halbe Pixel
  int priorAge_ = 0;
  ImageF sub_;
  float coverage_ = 0, meanScore_ = 0;
};
}  // namespace scany

// Kameraverfolgung: projektives Punkt-zu-Ebene-ICP gegen das Modell, optional mit Bildhelligkeit, Markern und Kreiselsensor.
#pragma once
#include <deque>
#include <optional>

#include "recon/tsdf.h"
#include "sensor/depth.h"
#include "usb/otter.h"
namespace scany {

struct TrackFrame {
  double t = 0;
  static constexpr int L = 3;
  RigModel cam[L];           // 0 = fein (~320 Pixel breit)
  ImageF z[L];
  Image<Vec3f> n[L];
  ImageU8 gray[L];           // registriert, 0 = unbekannt; leer ohne Farbe
  size_t valid = 0;          // gültige Pixel der feinen Stufe
  float centerZ = 0;         // Median in der Bildmitte
  /// z0: Tiefenbild der feinen Stufe. gray0 darf leer sein.
  void build(const ImageF& z0, const RigModel& cam0, const ImageU8* gray0);
};

struct MarkerPair { Vec3f cam, world; };
struct TrackOptions {
  bool photometric = false;
  float photoWeight = 0.02f;       // mm je Graustufe
  float maxDist = 8;               // mm auf der groben Stufe
  std::optional<Mat3f> rotPrior;   // vorhergesagte Drehung (Welt <- Kamera) aus dem Kreiselsensor
  float rotPriorSigma = 0.004f;    // rad
  std::vector<MarkerPair> markers;
  int coarseIterations = 10;
};
struct TrackResult {
  Pose pose = Pose::Identity();
  bool converged = false;
  float fitness = 0;               // Anteil der im Modellblickfeld liegenden Punkte mit passendem Partner
  float overlap = 0;               // Anteil aller Punkte, die überhaupt auf bekanntes Modell treffen
  float rmse = 0;                  // mm
  float weakest = 1;               // kleinster relativer Eigenwert (0 = Form lässt Verschieben/Drehen zu)
  size_t used = 0;
};
TrackResult trackFrame(const TrackFrame& f, const ModelView& model, const Pose& init, const TrackOptions& o);

/// Kreiselsensor: Zwischenspeicher + laufende Selbstkalibrierung der Einbaulage gegenüber der Kamera.
class GyroAid {
 public:
  void add(const usb::ImuSample* s, int n);
  /// Drehung des Sensors zwischen zwei Zeitpunkten (Sensorachsen); false, wenn Daten fehlen.
  bool rotation(double t0, double t1, Mat3f& R) const;
  /// Nach gut verfolgtem Bild: Relativdrehung der Kamera (cam0 <- cam1) im gleichen Zeitraum -> verfeinert die Einbaulage.
  void learn(const Mat3f& camDelta, double t0, double t1);
  bool ready() const { return ready_; }
  bool mirrored() const { return mirrored_; }   // Sensorachsen sind linkshändig (Drehsinn umgekehrt); wird beim Vorhersagen berücksichtigt
  /// Vorhergesagte Relativdrehung cam0 <- cam1
  bool predict(double t0, double t1, Mat3f& R) const;
  double lastTime() const;
  float rateDps() const;                        // aktueller Betrag der Drehrate
  void setExtrinsic(const Mat3f& R) { std::lock_guard<std::mutex> l(mu_); C_ = R; ready_ = true; mirrored_ = false; }
  Mat3f extrinsic() const { std::lock_guard<std::mutex> l(mu_); return C_; }
 private:
  mutable std::mutex mu_;
  std::deque<usb::ImuSample> buf_;
  Vec3f bias_ = Vec3f::Zero(); int biasN_ = 0;
  Mat3d H_ = Mat3d::Zero();
  double wSum_ = 0, e2_ = 0;
  Mat3f C_ = Mat3f::Identity();                 // Kamera <- Sensor
  bool ready_ = false, mirrored_ = false;
};
}  // namespace scany

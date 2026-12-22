// Kalibrierung mit einer ebenen Punkteplatte. Die Korrektur wirkt auf die inverse Tiefe:
//   1/z' = k * (1/z) + e + q0*x² + q1*x*y + q2*y²      (x, y: Blickrichtung (u-cx)/fx, (v-cy)/fy)
// k, e: Massstab und Abstandsfehler (verschobene/verdrehte Kameras); q: Wölbung ebener Flächen.
// Die Werkskalibrierung im Scanner bleibt unangetastet; die Korrektur liegt auf dem Handy.
#pragma once
#include <optional>

#include "sensor/camera.h"
#include "sensor/markers.h"
namespace scany {
struct DepthCorrection {
  double k = 1, e = 0, q[3] = {0, 0, 0};
  bool identity() const { return k == 1 && e == 0 && !warps(); }
  bool warps() const { return q[0] != 0 || q[1] != 0 || q[2] != 0; }
  DepthLaw apply(const DepthLaw& l) const { return {(float)(l.a / k), (float)(l.b + e * l.a / k)}; }
  /// Wölbung im Rohbild ausgleichen; l = Werksgesetz, m = Modell des Rohbilds.
  void unwarp(ImageU16& raw, const RigModel& m, const DepthLaw& l) const;
};

/// Eine Aufnahme der Platte.
struct BoardView {
  float distance = 0, tilt = 0, extent = 0;   // mm, Grad, Anteil des Bildfelds (Breite)
  int dots = 0;                               // im Raster eingeordnete Punkte
  Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();   // Normalgleichung 1/z = [x y 1 | x² xy y²]
  Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
  double c = 0, n = 0, z4 = 0;                // Quadratsumme, Anzahl, mittleres z² (Umrechnung in mm)
  std::vector<Vec3d> ray;                     // Strahl der Farbkamera je Punkt (im Tiefensystem)
  std::vector<Eigen::Vector2i> ij;            // Rasterplatz
  Vec3d origin = Vec3d::Zero();
};
struct BoardResult {
  bool ok = false, absolute = false;
  DepthCorrection corr;
  double pitchMeasured = 0, pitch = 0;        // Punktabstand laut Werkskalibrierung / verwendet
  double flatBefore = 0, flatAfter = 0;       // Abweichung von der Ebene in mm (rms)
  double scaleBefore = 0, scaleAfter = 0;     // mittlerer Massfehler in %
  double maxAfter = 0;
  int views = 0; double zMin = 0, zMax = 0;
  std::string message;
};
/// z: Tiefe in mm (Werkskalibrierung), uv: Farbpixel (volle Auflösung), gray: Farbbild in Helligkeit, s = Auflösung gray/voll.
/// Bei Misserfolg nennt why den Grund (deutsch, für die Anzeige).
std::optional<BoardView> analyseBoard(const ImageF& z, const RigModel& m, const Image<Vec2f>& uv, const ImageU8& gray, float s, std::string* why, std::vector<Marker2D>* seen = nullptr);
/// pitch 0: wahrer Punktabstand unbekannt -> nur der Abstandsfehler wird bestimmt, der Gesamtmassstab bleibt.
BoardResult solveBoard(const std::vector<BoardView>& v, double pitch);
}  // namespace scany

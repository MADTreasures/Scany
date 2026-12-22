// Runde Klebemarker (heller Kreis mit dunklem Rand) im Farbbild finden und ihre Mitte im Raum bestimmen.
#pragma once
#include "sensor/camera.h"
namespace scany {
struct Marker2D { float u, v, r; float quality; };
/// gray: Farbbild als Helligkeit (beliebige Auflösung).
std::vector<Marker2D> detectMarkers(const ImageU8& gray, float minRadius = 2.5f, float maxRadius = 40, size_t maxCount = 60);
/// z: Tiefenbild in mm, uv: zugehöriges Farbpixel je Tiefenpixel (gleiche Skala wie die Marker; u<0 = ungültig).
/// Mitte = Schnitt des Farbstrahls mit der Ebene durch die Umgebung des Markers. Ergebnis im Tiefenkamera-System.
std::vector<Vec3f> locateMarkers(const std::vector<Marker2D>& m, const ImageF& z, const RigModel& cam, const Image<Vec2f>& uv);
/// Marker-Karte des Scans: ordnet beobachtete Marker bekannten zu und mittelt neue ein.
struct MarkerMap {
  struct Entry { Vec3f p; int n = 1; };
  std::vector<Entry> m;
  int match(const Vec3f& world, float tol) const;
  void update(const std::vector<Vec3f>& cam, const Pose& worldFromCam, float tol = 3);
  std::vector<Vec3f> points(int minSeen = 2) const { std::vector<Vec3f> r; for (auto& e : m) if (e.n >= minSeen) r.push_back(e.p); return r; }
};
}  // namespace scany

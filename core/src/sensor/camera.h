// Kameramodell im Arbeitssystem: x rechts, y unten, z nach vorn (mm), Bilder nicht gespiegelt.
#pragma once
#include <string>

#include "base/types.h"
#include "usb/otter.h"
namespace scany {

/// Tiefengesetz: z = a / (roh + b), roh = 0 -> ungültig. Gilt für Chip-Tiefe (Y10/Y14) und Stereo-Disparität (Festkomma).
struct DepthLaw { float a = 0, b = 0; float z(uint16_t r) const { return r ? a / (r + b) : 0.f; } };

struct RigModel {
  int w = 0, h = 0;                       // Tiefenbild
  float fx = 0, fy = 0, cx = 0, cy = 0;   // rektifiziert, verzeichnungsfrei
  bool hasColor = false;
  int cw = 0, ch = 0;
  float cfx = 0, cfy = 0, ccx = 0, ccy = 0;
  float cd[8]{};                          // k1..k6, p1, p2
  Mat3f R = Mat3f::Identity();            // Farbe = R * Tiefe + T
  Vec3f T = Vec3f::Zero();
  float baselineFocal = 0;                // unit*Basis*Brennweite (mm*px): z = bf / (Disparität + dispOffset)
  float dispOffset = 0;
  float dispScale = 1;                    // Bildbreite relativ zur Auflösung, für die bf und dispOffset gelten (nur Stereo)
  bool mirrored = false;                  // Rohbild musste gespiegelt werden, um ins Arbeitssystem zu kommen
  std::string source;                     // "Werkskalibrierung" oder Hinweis

  RigModel scaled(float s) const;         // nur Tiefenteil skaliert (Pixelmitten auf ganzen Zahlen)
  Vec3f backproject(float u, float v, float z) const { return {(u - cx) / fx * z, (v - cy) / fy * z, z}; }
  /// Farbpixel (verzeichnet) zu einem Punkt im Tiefen-Kamerasystem; false = hinter der Kamera/ausserhalb.
  bool colorPixel(const Vec3f& p, float& u, float& v) const;
  std::string toJson() const;
  static RigModel fromJson(const std::string& s);
};

/// Baut das Modell aus der Werkskalibrierung für die verwendeten Bildgrössen. Wirft scany::Error, wenn Daten unbrauchbar sind.
/// chip: Tiefe kommt vom Tiefenchip (Rohbild = Wirklichkeit). Stereo: IR-Rohbilder sind gespiegelt (= Werkssystem).
RigModel buildRig(const usb::FactoryCalib& f, int depthW, int depthH, int colorW, int colorH);
DepthLaw chipLaw(const RigModel& m, usb::Fmt fmt);
constexpr float kStereoFix = 32;          // Festkomma der Stereo-Disparität
DepthLaw stereoLaw(const RigModel& m);
/// Modell für Stereo auf dem verwendeten Bild: Disparität in Pixeln dieser Auflösung.
RigModel stereoRig(const RigModel& m);
/// Farbe auf das Tiefenbild übertragen. rgb: Farbbild (3 Kanäle, evtl. verkleinert). out: wie z, 0,0,0 = ohne Farbe. uv: Farbpixel (volle Auflösung), u<0 ungültig.
void registerColor(const ImageF& z, const RigModel& m, const ImageU8& rgb, ImageU8& out, Image<Vec2f>* uv = nullptr);

}  // namespace scany

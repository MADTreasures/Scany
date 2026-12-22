// Texturierung aus Farbbildern (Schlüsselbilder des Scans).
#pragma once
#include "base/types.h"
namespace scany {
struct TextureView {
  ImageU8 rgb;                       // 3 Kanäle
  float fx, fy, cx, cy;              // Lochkamera, Pixelmitten auf ganzen Zahlen, Bild ist entzerrt
  Pose camFromModel = Pose::Identity();
  float sharpness = 1;               // relativ, größer = schärfer
};
struct TextureOptions { int maxSize = 4096; bool colorCorrection = true; };
/// Erzeugt m.UV + m.texture (Atlas). Ansichtsauswahl pro Dreieck mit Verdeckungstest, Glättung der Zuordnung,
/// Nahtausgleich, Auffüllen nicht gesehener Bereiche aus Nachbarn/Eckpunktfarben.
/// loadView wird bei Bedarf pro Ansicht aufgerufen (Bilder müssen nicht alle gleichzeitig im Speicher liegen).
struct TextureViewInfo { int w, h; float fx, fy, cx, cy; Pose camFromModel = Pose::Identity(); float sharpness = 1; };
void textureMesh(Mesh& m, const std::vector<TextureViewInfo>& views, const std::function<ImageU8(int)>& loadRgb,
                 const TextureOptions& o, const Progress& p = {});
/// Eckpunktfarben aus der Textur übernehmen bzw. Farbkorrektur auf Farben + Textur anwenden.
struct ColorAdjust { float brightness = 0 /*-1..1*/, contrast = 1, saturation = 1, temperature = 0 /*-1..1*/, gamma = 1; };
void adjustColors(Mesh& m, const ColorAdjust& a);
void adjustColors(PointCloud& c, const ColorAdjust& a);
void textureToVertexColors(Mesh& m);
}  // namespace scany

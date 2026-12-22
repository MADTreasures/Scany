// Dateiformate. Pfade sind lokale Dateien. Fehler -> scany::Error (deutsche Meldung).
#pragma once
#include "base/types.h"
namespace scany {
struct ExportOptions {
  float scale = 1;            // Einheitenumrechnung (1 = mm)
  bool zUp = false;           // Y-oben -> Z-oben drehen
  bool ascii = false;         // STL/PLY als Text
  bool colors = true;         // Farben/Textur mitschreiben (OBJ: MTL + JPEG daneben; 3MF/PLY: eingebettet)
  std::string name = "Scany"; // Objektname in 3MF/OBJ/STEP
};
/// Format nach Endung: .stl .obj .ply .3mf
void saveMesh(const std::string& path, const Mesh& m, const ExportOptions& o = {}, const Progress& p = {});
Mesh loadMesh(const std::string& path, const Progress& p = {});            // .stl .obj .ply .3mf
void savePointCloud(const std::string& path, const PointCloud& c, const ExportOptions& o = {});   // .ply .xyz .obj .stl-> Fehler
PointCloud loadPointCloud(const std::string& path);                         // .ply .xyz .obj
bool plyIsPointCloud(const std::string& path);                              // PLY ohne Dreiecke
/// JPEG (libjpeg-turbo). decode: 1 oder 3 Kanäle; robust gegen abgeschnittene Daten (Rückgabe leer bei Fehler).
ImageU8 jpegDecode(const uint8_t* data, size_t n, int channels, int scaleDenom = 1);
std::vector<uint8_t> jpegEncode(const ImageU8& img, int quality);
}  // namespace scany

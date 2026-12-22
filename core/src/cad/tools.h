// Messen, Vergleichen, Druckvorbereitung.
#pragma once
#include "base/types.h"
namespace scany {
/// Ausgleichskreis durch Punkte (>=3) im Raum: Mitte, Normale, Radius, rms.
struct CircleFit { Vec3f c{0, 0, 0}, n{0, 0, 1}; float r = 0, rms = 0; bool ok = false; };
CircleFit fitCircle3d(const std::vector<Vec3f>& pts);
/// Durchmesser an angetippter Stelle: lokales Umfeld auf Zylinder/Kugel prüfen (0 = nichts Rundes gefunden).
struct RoundMeasure { int kind = 0 /*0 nichts, 1 Zylinder, 2 Kugel*/; Vec3f c{0, 0, 0}, axis{0, 0, 1}; float radius = 0, rms = 0; bool concave = false; };
RoundMeasure measureRoundAt(const Mesh& m, int face, const Vec3f& p);
/// Wandstärke am Punkt: Strahl entgegen der Normalen bis zur Gegenseite (mm, <0 = keine).
float wallThicknessAt(const Mesh& m, int face, const Vec3f& p);
float angleBetweenFaces(const Mesh& m, int f1, int f2);     // Grad, lokale (geglättete) Normalen
/// Länge entlang der Oberfläche (geodätisch angenähert) und Schnittkontur.
float geodesicDistance(const Mesh& m, const Vec3f& a, int fa, const Vec3f& b, int fb, std::vector<Vec3f>* path);
std::vector<std::vector<Vec3f>> sectionContours(const Mesh& m, const Vec3f& n, float d);   // Polylinien im Schnitt n·x+d=0

struct DeviationStats { float mean = 0, meanAbs = 0, rms = 0, maxPos = 0, maxNeg = 0, p95 = 0; size_t count = 0; std::vector<int> histogram; float histLo = 0, histHi = 0; };
DeviationStats deviationStats(const std::vector<float>& dev, int bins, float range);

struct PrintCheck {
  bool closed = false; int holes = 0, nonManifold = 0, components = 0;
  double volume = 0, area = 0;            // mm³, mm²
  Vec3f size{0, 0, 0};
  double overhangArea = 0;                // mm² mit Überhang steiler als Grenzwinkel (ohne Auflagefläche)
  double contactArea = 0;                 // mm² Auflagefläche
  double minThickness = 0;                // mm (1-%-Perzentil der gesampelten Wandstärke)
  double thinFraction = 0;                // Anteil der Oberfläche unter der Mindestwandstärke
  double weightGrams = 0;                 // bei density, 100 % Füllung
  std::vector<std::string> hints;         // deutsche Hinweise
};
PrintCheck checkPrint(const Mesh& m, float overhangDeg, float minWall, float densityGcm3, const Progress& p = {});
struct PrintPrepOptions {
  bool repair = true, closeHoles = true, autoOrient = true, flatBase = true;
  float flatBaseCut = 0.2f;   // mm, so viel darf unten für eine ebene Auflage weggeschnitten werden
  float overhangDeg = 45;
  bool dropToBed = true;      // Z=0, X/Y zentriert
};
/// Bereitet das Netz vor (Z = Aufbaurichtung). Rückgabe: angewandte Transformation (vorher -> nachher).
Eigen::Affine3f preparePrint(Mesh& m, const PrintPrepOptions& o, const Progress& p = {});
/// Beste Aufstellrichtungen (Drehungen), nach Güte sortiert.
struct Orientation { Eigen::Matrix3f R; float overhangArea, contactArea, height, score; };
std::vector<Orientation> suggestOrientations(const Mesh& m, float overhangDeg, int maxCount);
/// Mit Wandstärke aushöhlen (nach innen), optional Ablaufloch Durchmesser drain (0 = keins).
void hollow(Mesh& m, float wall, float drain, const Progress& p = {});
}  // namespace scany

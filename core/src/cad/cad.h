// Reverse Engineering: Geometrieerkennung, exakte Rekonstruktion, parametrische Änderung, STEP.
// Interne Rechnung in double. Maße in mm, Winkel in Grad.
#pragma once
#include <cmath>
#include "base/types.h"
namespace scany::cad {

enum class Type : int {
  Freeform = 0, Plane = 1, Bore = 2 /*Innenzylinder*/, Shaft = 3 /*Außenzylinder*/, Sphere = 4, Cone = 5,
  Fillet = 6 /*Rundung zwischen zwei Flächen*/, Circle = 7 /*Kreis als Randkurve in einer Ebene*/, Rectangle = 8, Edge = 9, Slot = 10 /*Langloch*/
};

struct Feature {
  int id = -1;
  Type type = Type::Freeform;
  Vec3d p{0, 0, 0};          // Ebene: Schwerpunkt; Zylinder/Kegel: Achspunkt am Anfang; Kugel/Kreis/Rechteck: Mitte; Kante: Startpunkt
  Vec3d axis{0, 0, 1};       // Ebene/Kreis/Rechteck: Außennormale; Zylinder/Kegel/Rundung/Kante: Richtung (normiert)
  Vec3d u{1, 0, 0};          // Rechteck/Langloch: Längsrichtung
  double radius = 0;         // Zylinder/Kugel/Kreis/Rundung; Kegel: Radius bei p
  double length = 0;         // Zylinder/Kegel: Höhe bzw. Bohrungstiefe entlang axis; Kante: Länge; Rechteck/Langloch: Länge entlang u
  double width = 0;          // Rechteck/Langloch: Breite
  double angle = 0;          // Kegel: halber Öffnungswinkel; Kante: Winkel zwischen den Flächen (90 = rechtwinklig); Rundung: Bogenwinkel
  bool concave = false;      // Bohrung, Innenrundung, Innenkante, Hohlkugel
  bool through = false;      // Durchgangsbohrung
  int a = -1, b = -1;        // beteiligte/benachbarte Merkmale (Kante, Rundung: die zwei Flächen; Kreis/Rechteck: Trägerebene in a)
  double rms = 0, maxDev = 0;    // Abweichung Scan <-> ideale Form
  double coverage = 0;           // Zylinder/Kreis: abgedeckter Winkel in Grad (360 = rundum)
  double area = 0;               // mm² der zugeordneten Dreiecke
  float confidence = 0;          // 0..1
  bool exact = false;            // bereits exakt rekonstruiert
  std::vector<int> neighbors;    // ids angrenzender Flächenmerkmale
};

struct AnalyzeOptions {
  double tolerance = 0;      // mm, 0 = automatisch aus dem geschätzten Rauschen
  double minArea = 0;        // mm², 0 = automatisch
  double sensitivity = 0.5;  // 0 grob .. 1 fein
};

/// Ein Bauteil in Bearbeitung: Netz + erkannte Merkmale. mesh.tag[f] = id des Flächenmerkmals (Plane..Fillet) oder -1.
struct Part {
  Mesh mesh;
  std::vector<Feature> features;
  double noise = 0;          // geschätztes Rauschen (mm)
  double tolerance = 0;      // verwendete Toleranz
  const Feature* find(int id) const { for (auto& f : features) if (f.id == id) return &f; return nullptr; }
  Feature* find(int id) { return const_cast<Feature*>(static_cast<const Part*>(this)->find(id)); }
};

/// Erkennt Ebenen, Zylinder (Bohrung/Welle), Kugeln, Kegel, Rundungen und daraus Kanten, Kreise, Rechtecke, Langlöcher.
Part analyze(const Mesh& m, const AnalyzeOptions& o = {}, const Progress& p = {});

// ---- Beziehungen / Vorschläge ---------------------------------------------------------------
enum class RelType : int { Parallel = 0, Perpendicular = 1, Coaxial = 2, EqualRadius = 3, Coplanar = 4, AngleRound = 5 };
struct Relation { RelType type; int a, b; double value; /*Winkel/Abstand gemessen*/ double target; };
std::vector<Relation> findRelations(const Part& part, double angleTolDeg, double distTol);
/// "Rundes" Wunschmaß zu einem Messwert (z. B. 7.94 -> 8.0), abhängig von der Unsicherheit.
double suggestDimension(double value, double uncertainty);

// ---- Korrektur ------------------------------------------------------------------------------
struct CorrectOptions {
  bool parallelPerpendicular = true;  // fast parallele/rechtwinklige Flächen exakt ausrichten
  bool coaxial = true;                // fast gleiche Achsen zusammenlegen
  bool roundDimensions = false;       // Maße auf runde Werte setzen (suggestDimension)
  double angleTol = 1.5;              // Grad
  std::vector<int> only;              // leer = alle; sonst nur diese Merkmale
};
/// Automatische Geometriekorrektur: Parameter unter Nebenbedingungen ausgleichen, dann das Netz exakt auf die idealen
/// Flächen setzen; Kanten werden zu exakten Schnittkurven, Bohrungen exakt rund. Merkmale danach exact=true.
void correct(Part& part, const CorrectOptions& o, const Progress& p = {});

/// Einzelnes Merkmal ändern. Nur gesetzte Werte (nicht NaN) werden angewandt; Geometrie danach exakt.
struct Edit {
  double diameter = NAN;     // Bohrung/Welle/Kugel/Kreis (Kreis -> zugehöriger Zylinder)
  double radius = NAN;       // Rundung
  double length = NAN;       // Bohrungstiefe (Sackloch), Wellenhöhe, Rechteck/Langloch-Länge
  double width = NAN;        // Rechteck-/Langlochbreite
  double angle = NAN;        // Kante: Winkel zwischen a und b (b wird gedreht); Kegel: halber Öffnungswinkel
  double offset = NAN;       // Ebene: entlang der Normalen verschieben (mm, + = Material auftragen)
  Vec3d move = Vec3d::Constant(NAN);   // Bohrung/Welle/Kugel verschieben (mm)
  int alignTo = -1;          // Achse/Normale exakt nach Merkmal ausrichten
  int alignMode = 0;         // 0 parallel, 1 rechtwinklig, 2 koaxial
};
void edit(Part& part, int featureId, const Edit& e, const Progress& p = {});
/// Abstand zweier paralleler Ebenen bzw. Achsabstand zweier Zylinder exakt setzen (b wird bewegt).
void setDistance(Part& part, int a, int b, double distance, const Progress& p = {});
/// Merkmal entfernen: Bohrung verschließen, Rundung -> scharfe Kante, Zapfen abtragen.
void removeFeature(Part& part, int featureId, const Progress& p = {});
/// Neue exakte Geometrie. point liegt auf der Oberfläche, axis zeigt nach außen. depth<=0: durchgehend.
void addBore(Part& part, const Vec3d& point, const Vec3d& axis, double diameter, double depth, const Progress& p = {});
void addShaft(Part& part, const Vec3d& point, const Vec3d& axis, double diameter, double height, const Progress& p = {});
void addBox(Part& part, const Vec3d& point, const Vec3d& axis, const Vec3d& u, double length, double width, double height /*<0 = Tasche*/, const Progress& p = {});
/// Manuell ausgewählte Dreiecke als bestimmte Form behandeln (Typ erzwingen, Freeform = automatisch wählen). Rückgabe id.
int fitSelection(Part& part, const std::vector<int>& faces, Type type);

// ---- STEP -----------------------------------------------------------------------------------
struct StepReport { int planes = 0, cylinders = 0, cones = 0, spheres = 0, facets = 0; bool solid = false; std::string note; };
/// STEP AP214. Erkannte Flächen werden als echte analytische Flächen geschrieben, Rest als ebene Facetten
/// (vorher ggf. auf maxFacets reduziert). solid=true wenn geschlossen (MANIFOLD_SOLID_BREP), sonst Schalenmodell.
StepReport exportStep(const std::string& path, const Part& part, const std::string& name, int maxFacets = 20000, const Progress& p = {});

}  // namespace scany::cad

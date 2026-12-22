// Interne Bausteine der Geometrieerkennung/-rekonstruktion (nicht Teil der öffentlichen Schnittstelle).
#pragma once
#include <map>
#include <set>
#include "cad/cad.h"

namespace scany::cad {

constexpr double kPi = 3.14159265358979323846;
constexpr int kFree = -1;     // Dreieck gehört zu keiner analytischen Fläche
constexpr int kGone = -3;     // Dreieck wird entfernt, angrenzende Flächen schließen die Lücke
constexpr int kBorder = -2;   // offener Netzrand (nur als rechte Seite einer Randkette)
inline double rad(double d) { return d * kPi / 180; }
inline double deg(double r) { return r * 180 / kPi; }

/// Intern: Aufbau der neuen Topologie nicht möglich (region = betroffene Fläche).
struct TopoError : std::runtime_error {
  int region;
  TopoError(const std::string& w, int r = -1) : std::runtime_error(w), region(r) {}
};

// ---- Nachbarschaft --------------------------------------------------------------------------
struct Topo {
  std::vector<Vec3i> ff;        // Nachbar über Kante (k, k+1); -1 = Rand
  std::vector<int> off, vf;     // Eckpunkt -> Dreiecke (CSR)
};
Topo buildTopo(const Mesh& m);
/// Entartete/doppelte Dreiecke und nicht-mannigfaltige Stellen entfernen; identische Punkte verschmelzen.
void cleanMesh(Mesh& m);
double medianEdge(const Mesh& m);

// ---- Analytische Flächen --------------------------------------------------------------------
enum class SK : int { None = 0, Plane, Cyl, Sphere, Cone };
struct Surf {
  SK k = SK::None;
  Vec3d p{0, 0, 0}, n{0, 0, 1};   // Ebene: Punkt/Außennormale; Zylinder/Kegel: Achspunkt/-richtung; Kugel: Mitte
  double r = 0, al = 0;           // Radius (Kegel: bei p); Kegel: halber Winkel (rad), Radius wächst entlang n
  bool concave = false;           // Material außen (Bohrung, Hohlkugel)
  double dist(const Vec3d& x) const;     // vorzeichenbehaftet (radial nach außen positiv)
  Vec3d grad(const Vec3d& x) const;      // Einheitsgradient von dist
  Vec3d normal(const Vec3d& x) const { return concave ? Vec3d(-grad(x)) : grad(x); }  // Außennormale des Materials
  Vec3d project(const Vec3d& x) const;
};
void frameOf(const Vec3d& n, Vec3d& e1, Vec3d& e2);   // e1,e2,n rechtshändig, deterministisch
Surf surfOf(const Feature& f);
bool isSurface(const Feature& f);
bool isRound(Type t);

/// Robuste geometrische Ausgleichsrechnung (Gauß-Newton/LM, Tukey-Gewichte). fixAxis: Richtung bleibt fest.
struct FitPts { std::vector<Vec3d> x, n; std::vector<double> w; };
bool fitPlane(const FitPts& q, Surf& s, double* rms, bool fixN = false);
bool initCyl(const FitPts& q, Surf& s);
bool initSphere(const FitPts& q, Surf& s);
bool initCone(const FitPts& q, Surf& s);
bool refine(const FitPts& q, Surf& s, double* rms, bool fixAxis = false, bool fixCenter = false);

/// Punkt auf den Schnitt mehrerer Flächen bringen (Minimalnorm-Gauß-Newton). Rückgabe Restabweichung.
double solvePoint(const std::vector<Surf>& s, Vec3d& x);
bool tangentPair(const Surf& pl, const Surf& cy, double tol);

// ---- Zerlegung des Netzes in Flächenstücke --------------------------------------------------
struct Chain {
  int a = -1, b = -1;       // a liegt links der Laufrichtung, b rechts (kFree/kBorder möglich)
  bool closed = false;
  std::vector<int> v;       // Eckpunkte; geschlossen: ohne Wiederholung des ersten
  int fa = -1, fb = -1;     // je ein angrenzendes Dreieck
};
std::vector<Chain> traceChains(const Mesh& m, const Topo& t, const std::vector<int>& lab);
/// Schmale Übergangsstreifen (Kantenrundungen) den angrenzenden Flächen zuschlagen. only: nur Streifen an diesen Flächen.
std::vector<int> absorbTransitions(const Mesh& m, const Topo& t, const std::vector<int>& tag, double width, double h,
                                   const std::map<int, Surf>& surf, double tol, const std::set<int>* only = nullptr);
double transitionWidth(double tol, double h);
std::map<int, Surf> surfaces(const Part& part);

/// Randebenen offener Netze: Kette -> Ebene
struct RebuildSpec {
  std::vector<int> lab;          // Zuordnung je Dreieck (Übergänge bereits zugeschlagen)
  std::vector<int> orig;         // ursprüngliche Zuordnung (nur diese Dreiecke dürfen erhalten bleiben)
  std::set<int> snap;            // diese Flächen werden exakt
  std::set<std::pair<int, int>> force;   // zusätzlich exakte Schnittkurven (kleinere id zuerst), ohne die Flächen selbst zu glätten
  std::map<int, Surf> old;       // Flächenlage vor der Änderung (für verschobene Merkmale)
  double tol = 0.1, h = 0.4;
};
/// Baut das Netz so um, dass alle Flächen aus snap exakt sind und sich in exakten Kurven schneiden.
Mesh rebuild(const Mesh& in, const std::map<int, Surf>& surf, const RebuildSpec& sp, const Progress& p = {});
int circleSegments(double r);
/// Schneiden sich A und B in einem Kreis? (Mitte, Achse, Radius)
bool circleOf(const Surf& A, const Surf& B, const Vec3d& near, Vec3d& c, Vec3d& n, double& r);

/// Farben neuer Eckpunkte aus dem alten Netz übernehmen (firstNew = erster neuer Punkt).
void transferColors(const Mesh& from, Mesh& to, const std::vector<uint8_t>* need = nullptr);
bool isCleanManifold(const Mesh& m, std::string* why = nullptr);

/// Länge, Lage, Fläche, Nachbarn neu bestimmen und abgeleitete Merkmale (Kanten, Kreise, ...) mit stabilen ids erzeugen.
void updateFeatures(Part& part, bool measure);
void measureFeature(const Mesh& m, const std::vector<int>& faces, Feature& f, double noise);
void applyFilletGeometry(Part& part);   // Rundungsachsen exakt tangential zu den Nachbarebenen
void adjustParameters(Part& part, const CorrectOptions& o);
FitPts regionPoints(const Mesh& m, const Topo& t, const std::vector<int>& tag, int id, bool erode, size_t maxN);

/// rebuild mit Ausweichstrategie: nicht aufbaubare Flächen (außer must) bleiben unverändert. Rückgabe: eingefrorene Flächen.
std::set<int> rebuildPart(Part& part, RebuildSpec sp, const std::set<int>& must, const Progress& p);
/// Offene Ränder mit Deckelflächen schließen; Rückgabe: Anzahl angehängter Dreiecke
size_t closeOpen(Mesh& m);
/// Exakte Boolesche Operation: Werkzeug (geschlossen, tag = neue Merkmals-ids) abziehen/hinzufügen. Offene Netze werden
/// vorübergehend geschlossen.
Mesh booleanTool(const Mesh& m, const Mesh& tool, bool add);
}  // namespace scany::cad

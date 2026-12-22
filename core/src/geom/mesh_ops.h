// Netz- und Punktwolkenbearbeitung. Alle Funktionen sind zustandslos und arbeiten in Millimetern.
// Lange Operationen bekommen Progress (kann Cancelled werfen). Fehler -> scany::Error mit deutscher Meldung.
#pragma once
#include "base/types.h"

namespace scany {

// ---- Grundlagen -----------------------------------------------------------------------------
void computeNormals(Mesh& m);                       // flächengewichtet pro Eckpunkt
Vec3f faceNormal(const Mesh& m, int f);             // normiert (0 bei entarteten Dreiecken)
double meshArea(const Mesh& m);                     // mm²
double meshVolume(const Mesh& m);                   // mm³ (vorzeichenbehaftet; nur sinnvoll wenn geschlossen)
void compact(Mesh& m);                              // unbenutzte Eckpunkte entfernen (N/C/tag/UV bleiben konsistent)
void removeFaces(Mesh& m, const std::vector<uint8_t>& del);   // del.size()==F.size(); ruft compact()
void append(Mesh& a, const Mesh& b);                // b an a anhängen (Attribute werden angeglichen)
void transform(Mesh& m, const Eigen::Affine3f& T);
void transform(PointCloud& c, const Eigen::Affine3f& T);

struct MeshStats {
  size_t vertices = 0, faces = 0, components = 0, boundaryEdges = 0, boundaryLoops = 0, nonManifoldEdges = 0;
  bool closed = false;
  double area = 0, volume = 0;
  BBox box;
};
MeshStats meshStats(const Mesh& m);

// ---- Topologie / Reparatur ------------------------------------------------------------------
int weldVertices(Mesh& m, float eps);                       // Rückgabe: Anzahl verschmolzener Punkte
/// Entartete/doppelte Dreiecke, nicht-mannigfaltige Kanten + Punkte beseitigen, Orientierung vereinheitlichen.
/// Ergebnis ist garantiert eine orientierte 2-Mannigfaltigkeit (evtl. mit Rand).
void repairMesh(Mesh& m, const Progress& p = {});
std::vector<int> faceComponents(const Mesh& m, int* count);  // Zusammenhangskomponente je Dreieck
/// Kleine Inseln entfernen: behält Komponenten mit >= minFraction der Dreiecke der größten; keepLargestOnly = nur die größte.
int removeSmallComponents(Mesh& m, float minFraction, bool keepLargestOnly = false);
struct HoleInfo { std::vector<int> loop; float perimeter; Vec3f center; Vec3f normal; float diameter; };
std::vector<HoleInfo> findHoles(const Mesh& m);              // Randschleifen, größter Umfang zuerst
enum class HoleFill { Flat, Smooth };                        // Smooth = krümmungsstetig (Fairing), Flat = minimal
/// Einzelnes Loch schließen (Loop aus findHoles). Neue Dreiecke in Größe des Umfelds verfeinert, Farben interpoliert.
void fillHole(Mesh& m, const HoleInfo& h, HoleFill mode);
int fillHoles(Mesh& m, float maxPerimeter, HoleFill mode, const Progress& p = {});  // <=0: alle; Rückgabe Anzahl

// ---- Glätten / Rauschen ---------------------------------------------------------------------
void smoothTaubin(Mesh& m, int iterations, float lambda = 0.5f, float mu = -0.53f,
                  const std::vector<uint8_t>* mask = nullptr, const Progress& p = {});
/// Merkmalserhaltend: bilaterale Normalenfilterung + Eckpunktanpassung. strength 0..1
void smoothBilateral(Mesh& m, int iterations, float strength, const std::vector<uint8_t>* mask = nullptr, const Progress& p = {});
void sharpenMesh(Mesh& m, float amount);                     // Details betonen
/// Stachel/Ausreißer: Eckpunkte, die stark von ihrer Umgebung abweichen, zurückholen. Rückgabe Anzahl.
int removeSpikes(Mesh& m, float sensitivity /*0..1*/);

// ---- Auflösung ------------------------------------------------------------------------------
/// Quadric-Error-Metrics; erhält Ränder, Farben, tag. targetFaces >= 4 oder maxError (mm) > 0.
/// Texturen werden dabei (wie auch bei remeshIsotropic) in Eckpunktfarben übertragen, UV entfällt.
void decimate(Mesh& m, size_t targetFaces, float maxError = 0, const Progress& p = {});
void subdivide(Mesh& m);                                     // Loop-Unterteilung 1->4
void remeshIsotropic(Mesh& m, float edgeLength, int iterations, const Progress& p = {});

// ---- Schneiden ------------------------------------------------------------------------------
/// Alles auf der Seite dot(n,x)+d < 0 entfernen; cap = Schnittfläche (planar) schließen.
void cutPlane(Mesh& m, const Vec3f& n, float d, bool cap);

// ---- Punktwolken ----------------------------------------------------------------------------
int removeOutliers(PointCloud& c, int k, float stdMul, const Progress& p = {});      // statistisch
int removeIsolatedClusters(PointCloud& c, float linkDist, float minFraction);
void voxelDownsample(PointCloud& c, float voxel);
void estimateNormals(PointCloud& c, int k, const Vec3f* viewpoint = nullptr, const Progress& p = {});  // sonst konsistent orientiert (MST)
void smoothMls(PointCloud& c, float radius, const Progress& p = {});
PointCloud samplePoints(const Mesh& m, size_t n);            // flächengleichverteilt, mit Normalen + Farben
struct PoissonOptions { int depth = 9; float pointWeight = 4; float trim = 6 /*0 = nicht beschneiden -> geschlossen*/; bool color = true; };
Mesh poissonMesh(const PointCloud& c, const PoissonOptions& o, const Progress& p = {});

// ---- Räumliche Suche ------------------------------------------------------------------------
class PointIndex {  // KD-Baum über Punkte (Kopie der Koordinaten)
 public:
  explicit PointIndex(const std::vector<Vec3f>& P);
  ~PointIndex();
  int nearest(const Vec3f& q, float* dist2 = nullptr) const;
  void knn(const Vec3f& q, int k, std::vector<int>& idx, std::vector<float>& d2) const;
  void radius(const Vec3f& q, float r, std::vector<int>& idx) const;
 private:
  struct Impl; std::unique_ptr<Impl> d;
};
struct RayHit { int face = -1; float t = 0; Vec3f bary{0, 0, 0}; Vec3f p{0, 0, 0}; };
class MeshIndex {  // BVH über Dreiecke (hält Referenz auf m; m darf solange nicht verändert werden)
 public:
  explicit MeshIndex(const Mesh& m);
  ~MeshIndex();
  RayHit raycast(const Vec3f& o, const Vec3f& dir, float tMax = 1e30f) const;  // nächster Treffer, beidseitig
  struct Closest { int face = -1; Vec3f p{0, 0, 0}; float dist = 1e30f; };
  Closest closest(const Vec3f& q, float maxDist = 1e30f) const;
 private:
  struct Impl; std::unique_ptr<Impl> d;
};
/// Vorzeichenbehaftete Abweichung jedes Eckpunkts von a zur Oberfläche b (mm; NaN wenn > maxDist).
std::vector<float> deviation(const Mesh& a, const Mesh& b, float maxDist, const Progress& p = {});

}  // namespace scany

// Ausrichten (Registrieren) und Zusammenführen mehrerer Scans.
#pragma once
#include "base/types.h"
namespace scany {
struct RegResult {
  Pose T = Pose::Identity();   // Ziel <- Quelle
  float fitness = 0;           // Anteil der Quellpunkte mit Partner innerhalb maxDist (0..1)
  float rmse = 0;              // mm über die Partner
  bool ok = false;
};
struct IcpOptions { float maxDist = 5; int iterations = 50; bool pointToPlane = true; float trim = 0.9f; bool useColor = false; };
/// Punkt-zu-Ebene-ICP (Ziel braucht Normalen; werden sonst geschätzt), robust gewichtet, maxDist wird schrittweise verkleinert.
RegResult icp(const PointCloud& src, const PointCloud& dst, const Pose& init, const IcpOptions& o, const Progress& p = {});
/// Vollautomatisch ohne Startwert: FPFH-Merkmale + RANSAC + ICP; mehrere Auflösungen. Teilüberlappung ab ca. 25 % muss gehen.
RegResult registerGlobal(const PointCloud& src, const PointCloud& dst, const Progress& p = {});
/// Manuell: >=3 Punktpaare (Quelle/Ziel gleich lang) -> Kabsch, danach optional ICP-Feinausrichtung durch den Aufrufer.
RegResult registerPoints(const std::vector<Vec3f>& src, const std::vector<Vec3f>& dst);
/// Marker: Zuordnung zweier Marker-Mengen (Kreismittelpunkte) nur über Abstände; min. 3 gemeinsame (nicht kollineare) Marker.
RegResult registerMarkers(const std::vector<Vec3f>& src, const std::vector<Vec3f>& dst, float tol = 1.0f);
/// Mehrere Scans gleichzeitig: paarweise Kanten + globale Posengraph-Optimierung. poses[0] bleibt fest (Eingabe = Startwerte).
/// Rückgabe: pro Scan Ergebnis; ok=false für Scans ohne genügend Überlappung.
std::vector<RegResult> refineMulti(const std::vector<const PointCloud*>& clouds, std::vector<Pose>& poses, float maxDist, const Progress& p = {});
/// Allgemeine Posengraph-Optimierung (SE3, robust). edges: T_ab = Pose von b im System a (a <- b), Gewicht.
struct PoseEdge { int a, b; Pose T_ab; float weight = 1; bool loop = false; };
void optimizePoseGraph(std::vector<Pose>& poses, const std::vector<PoseEdge>& edges, int iterations = 30);
/// Ausgerichtete Wolken zu einer verschmelzen (Überlappungen auf voxel zusammenfassen, Normalen/Farben mitteln).
PointCloud mergeClouds(const std::vector<const PointCloud*>& clouds, const std::vector<Pose>& poses, float voxel, const Progress& p = {});
}  // namespace scany

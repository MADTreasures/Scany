// Endgültige Auswertung eines Scans: Lagen global optimieren, fein verschmelzen, Netz + Punktwolke erzeugen.
#pragma once
#include <optional>

#include "recon/scan_store.h"
#include "recon/tsdf.h"
namespace scany {
struct FuseOptions { float voxel = 0; bool optimize = true, color = true; float minWeight = 0; size_t maxTriangles = 6000000; };
struct FuseResult { Mesh mesh; PointCloud cloud; float voxel = 0; int frames = 0, loops = 0; };
FuseResult fuseScan(const std::string& dir, const FuseOptions& o, const Progress& p = {});

/// Auflagefläche (Tisch, Drehteller): grosse Ebene, über der alles andere steht. n zeigt zum Objekt, n·x + d = 0.
struct BasePlane { Vec3f n{0, 1, 0}; float d = 0; float share = 0; };
std::optional<BasePlane> findBasePlane(const std::vector<Vec3f>& P, const std::vector<Vec3f>& N, float tol);
}  // namespace scany

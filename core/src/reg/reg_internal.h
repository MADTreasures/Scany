// Interne Helfer der Registrierung (nicht Teil der öffentlichen Schnittstelle).
#pragma once
#include <limits>
#include <memory>
#include <nanoflann.hpp>
#include <vector>

#include "base/parallel.h"
#include "base/types.h"
#include "reg/registration.h"

namespace scany::regi {

/// Schlanker KD-Baum ohne Kopie der Punkte (P muss leben bleiben), Suche mit Maximalradius.
class KdTree {
 public:
  explicit KdTree(const std::vector<Vec3f>& P) : a_{&P} {
    nanoflann::KDTreeSingleIndexAdaptorParams prm(
        12, nanoflann::KDTreeSingleIndexAdaptorFlags::None, P.size() > 20000 ? (unsigned)std::max(1, threadCount()) : 1u);
    if (!P.empty()) t_ = std::make_unique<Tree>(3, a_, prm);
  }
  /// Nächster Punkt innerhalb sqrt(max2), sonst -1.
  int nearest(const Vec3f& q, float max2, float* d2) const {
    if (!t_) return -1;
    uint32_t idx = 0;
    float dist = 0;
    nanoflann::RKNNResultSet<float, uint32_t> rs(1, max2);
    rs.init(&idx, &dist);
    t_->findNeighbors(rs, q.data());
    if (!rs.size()) return -1;
    if (d2) *d2 = dist;
    return (int)idx;
  }
  /// Bis zu k Nachbarn innerhalb sqrt(max2), sortiert. Rückgabe Anzahl.
  int knn(const Vec3f& q, int k, float max2, uint32_t* idx, float* d2) const {
    if (!t_) return 0;
    nanoflann::RKNNResultSet<float, uint32_t> rs(k, max2);
    rs.init(idx, d2);
    t_->findNeighbors(rs, q.data());
    return (int)rs.size();
  }
  size_t size() const { return a_.P->size(); }

 private:
  struct Adaptor {
    const std::vector<Vec3f>* P;
    size_t kdtree_get_point_count() const { return P->size(); }
    float kdtree_get_pt(size_t i, size_t d) const { return (*P)[i][(int)d]; }
    template <class B> bool kdtree_get_bbox(B&) const { return false; }
  };
  using Tree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, Adaptor>, Adaptor, 3, uint32_t>;
  Adaptor a_;
  std::unique_ptr<Tree> t_;
};

constexpr float kInf = std::numeric_limits<float>::infinity();

/// Voxel-Ausdünnung mit Mittelung (nach conf gewichtet); gegenüberliegende Flächen im selben Voxel bleiben
/// getrennt (Normalen). srcId (optional): Bitmaske der Herkunft je Punkt, wird verodert.
PointCloud voxelThin(const PointCloud& c, float voxel, std::vector<uint32_t>* srcMask = nullptr);
/// Ausdünnen auf ungefähr target Punkte. Liefert die Voxelgröße (0 = unverändert).
float thinToCount(const PointCloud& c, size_t target, PointCloud& out);
/// Nur endliche Punkte übernehmen.
PointCloud finiteOnly(const PointCloud& c);
/// Normalen per PCA (k Nachbarn). orient: konsistent per Spannbaum, nach außen gewendet.
/// noise (optional): Median der Restabweichung zur lokalen Ebene.
void pcaNormals(PointCloud& c, int k, bool orient, float* noise = nullptr);
/// Typischer Punktabstand (Median des nächsten Nachbarn, Stichprobe).
float medianSpacing(const std::vector<Vec3f>& P, const KdTree& t);
/// Kabsch (gewichtet, w darf nullptr sein). false = entartet (kollinear/zu wenige).
bool kabsch(const std::vector<Vec3f>& a, const std::vector<Vec3f>& b, const std::vector<float>* w, PoseD& T);
PoseD expSE3(const Eigen::Matrix<double, 6, 1>& x);  // x = (Drehung, Verschiebung)
Eigen::Matrix<double, 6, 1> logSE3(const PoseD& T);
Pose toFloat(const PoseD& T);
PoseD toDouble(const Pose& T);

/// ICP mit zusätzlichen Angaben für die globale Suche.
struct IcpDiag {
  bool degenerate = false;
  double minEig = 0;    // kleinster normierter Eigenwert (Bestimmtheit)
  float overlap = 0;
};
/// Vorbereitetes Ziel, damit mehrere ICP-Läufe Baum und Normalen teilen.
struct IcpTarget {
  PointCloud c;  // ausgedünnt, mit Normalen
  std::unique_ptr<KdTree> tree;
  float spacing = 0;
  bool orientedNormals = false;
  std::vector<uint8_t> border;  // Randpunkte offener Flächen (leer = nicht benutzen)
  std::vector<float> I;       // Helligkeit 0..1 (nur Farb-ICP)
  std::vector<Vec3f> gradI;   // Gradient in der Tangentialebene (1/mm)
};
std::shared_ptr<IcpTarget> prepareTarget(const PointCloud& dst, size_t maxPoints, bool color);
RegResult icpPrepared(const PointCloud& src, const IcpTarget& dst, const Pose& init, const IcpOptions& o,
                      IcpDiag* diag, const Progress& p, size_t maxSamples = 30000);

}  // namespace scany::regi

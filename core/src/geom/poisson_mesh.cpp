// Anbindung an PoissonRecon (nur Header). Genau eine Instanz: float, FEM-Grad 1, Neumann-Rand.
// Diese Datei wird in ein eigenes Ziel übersetzt und benutzt aus dem Kern nur Typen und parallelRange.
#include "PreProcessor.h"
#include "geom/poisson_compat.h"
#include "Reconstructors.h"

#include <cmath>
#include <mutex>
#include "geom/mesh_ops.h"
#include "geom/topology.h"

namespace scany::topo {
namespace {
namespace PR = PoissonRecon;
using Pt = PR::Point<float, 3>;
constexpr unsigned kSig = PR::FEMDegreeAndBType<PR::Reconstructor::Poisson::DefaultFEMDegree, PR::Reconstructor::Poisson::DefaultFEMBoundary>::Signature;
using Sigs = PR::IsotropicUIntPack<3, kSig>;
using Solver = PR::Reconstructor::Poisson::Solver<float, 3, Sigs>;
using Implicit = PR::Reconstructor::Implicit<float, 3, Sigs>;

struct CloudStream : PR::Reconstructor::InputOrientedSampleStream<float, 3> {
  const PointCloud& c;
  size_t i = 0;
  explicit CloudStream(const PointCloud& cloud) : c(cloud) {}
  void reset() override { i = 0; }
  bool read(Pt& p, Pt& n) override {
    for (; i < c.P.size(); i++) {
      const Vec3f &q = c.P[i], &m = c.N[i];
      float l = m.squaredNorm();
      if (!std::isfinite(q.sum()) || !std::isfinite(l) || !(l > 1e-12f)) continue;
      for (int k = 0; k < 3; k++) { p[k] = q[k]; n[k] = m[k]; }
      i++;
      return true;
    }
    return false;
  }
};

// Ausgabe kommt aus mehreren Threads; Reihenfolge = Rückgabewert
struct VertexStream : PR::Reconstructor::OutputLevelSetVertexStream<float, 3> {
  Mesh& m;
  std::vector<float>& d;
  std::mutex mu;
  VertexStream(Mesh& mesh, std::vector<float>& dens) : m(mesh), d(dens) {}
  size_t size() const override { return m.V.size(); }
  size_t write(const Pt& p, const Pt&, const float& w) override {
    std::lock_guard<std::mutex> l(mu);
    m.V.push_back(Vec3f(p[0], p[1], p[2]));
    d.push_back(w);
    return m.V.size() - 1;
  }
};
struct FaceStream : PR::Reconstructor::OutputFaceStream<2> {
  Mesh& m;
  std::mutex mu;
  explicit FaceStream(Mesh& mesh) : m(mesh) {}
  size_t size() const override { return m.F.size(); }
  size_t write(const std::vector<PR::node_index_type>& f) override {
    std::lock_guard<std::mutex> l(mu);
    for (size_t i = 1; i + 1 < f.size(); i++) m.F.push_back(Vec3i((int)f[0], (int)f[i], (int)f[i + 1]));
    return m.F.size() - 1;
  }
};
}  // namespace

void poissonSolve(const PointCloud& c, int depth, float pointWeight, int threads, Mesh& out, std::vector<float>& density) {
  static std::mutex mu;  // die Bibliothek hält ihren Thread-Zustand global
  std::lock_guard<std::mutex> l(mu);
  PR::ThreadPool::Threads = (unsigned)std::max(1, threads);
  PR::ThreadPool::ParallelizationType = threads > 1 ? PR::ThreadPool::ASYNC : PR::ThreadPool::NONE;
  PR::Reconstructor::Poisson::SolutionParameters<float> sp;
  sp.depth = (unsigned)depth;
  sp.fullDepth = std::min(5u, sp.depth);
  sp.pointWeight = pointWeight;
  sp.verbose = false;
  CloudStream in(c);
  std::unique_ptr<Implicit> impl(Solver::Solve(in, sp));
  PR::Reconstructor::LevelSetExtractionParameters ep;
  ep.outputDensity = true;
  ep.forceManifold = true;
  ep.verbose = false;
  VertexStream vs(out, density);
  FaceStream fs(out);
  impl->extractLevelSet(vs, fs, ep);
}

}  // namespace scany::topo

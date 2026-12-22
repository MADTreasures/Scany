// Interne Topologie-Helfer (nur für src/geom und src/io). Halbkante h = 3*f+i läuft von F[f][i] nach F[f][(i+1)%3].
#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>
#include "base/parallel.h"
#include "base/types.h"

namespace scany::topo {

inline int nxt(int h) { return h % 3 == 2 ? h - 2 : h + 1; }
inline int prv(int h) { return h % 3 == 0 ? h + 2 : h - 1; }
inline int from(const std::vector<Vec3i>& F, int h) { return F[h / 3][h % 3]; }
inline int to(const std::vector<Vec3i>& F, int h) { return F[h / 3][(h + 1) % 3]; }
inline bool finite(const Vec3f& p) { return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z()); }

/// Paralleles Sortieren (Blöcke sortieren, dann paarweise mischen).
template <class T, class Cmp>
void parallelSort(std::vector<T>& v, Cmp cmp) {
  size_t n = v.size(), blocks = 1;
  while (blocks < (size_t)threadCount() && blocks < 16) blocks *= 2;
  if (n < 50000 || blocks == 1) { std::sort(v.begin(), v.end(), cmp); return; }
  auto at = [&](size_t i) { return v.begin() + (ptrdiff_t)(n * i / blocks); };
  parallelFor(blocks, 1, [&](size_t i) { std::sort(at(i), at(i + 1), cmp); });
  std::vector<T> tmp(n);
  for (size_t w = 1; w < blocks; w *= 2) {
    parallelFor(blocks / (2 * w), 1, [&](size_t k) {
      size_t a = 2 * w * k;
      std::merge(at(a), at(a + w), at(a + w), at(a + 2 * w), tmp.begin() + (at(a) - v.begin()), cmp);
    });
    v.swap(tmp);
  }
}
template <class T>
void parallelSort(std::vector<T>& v) { parallelSort(v, std::less<T>()); }

struct UnionFind {
  std::vector<int> p;
  explicit UnionFind(size_t n) : p(n) { for (size_t i = 0; i < n; i++) p[i] = (int)i; }
  int find(int a) { while (p[a] != a) a = p[a] = p[p[a]]; return a; }
  bool unite(int a, int b) {
    a = find(a); b = find(b);
    if (a == b) return false;
    if (a < b) p[b] = a; else p[a] = b;
    return true;
  }
};

/// Halbkanten nach kleinerem Eckpunkt gruppiert, innerhalb nach dem anderen Eckpunkt sortiert.
struct EdgeBuckets {
  struct E { int v, h; };
  std::vector<uint32_t> off;
  std::vector<E> e;
};
EdgeBuckets edgeBuckets(const std::vector<Vec3i>& F, size_t nV);
/// fn(a, b, const E* e, int n) je ungerichteter Kante a<b (läuft seriell).
template <class Fn>
void forEachEdge(const EdgeBuckets& b, Fn&& fn) {
  for (size_t v = 0; v + 1 < b.off.size(); v++)
    for (uint32_t i = b.off[v]; i < b.off[v + 1];) {
      uint32_t j = i + 1;
      while (j < b.off[v + 1] && b.e[j].v == b.e[i].v) j++;
      fn((int)v, b.e[i].v, &b.e[i], (int)(j - i));
      i = j;
    }
}
/// Gegen-Halbkante; -1 = Rand, -2 = nicht mannigfaltig oder widersprüchlich orientiert.
std::vector<int> adjacency(const std::vector<Vec3i>& F, size_t nV, size_t* bad = nullptr);

/// Ecken (3*f+i) je Eckpunkt.
struct Corners { std::vector<uint32_t> off; std::vector<int> c; };
Corners vertexCorners(const std::vector<Vec3i>& F, size_t nV);
/// Nachbarpunkte je Eckpunkt (aus Kanten, ohne Dubletten); boundary[v]=1 für Randpunkte.
struct Neighbors { std::vector<uint32_t> off; std::vector<int> v; std::vector<uint8_t> boundary; };
Neighbors vertexNeighbors(const std::vector<Vec3i>& F, size_t nV, bool boundaryOnlyAlongBoundary);

void flipFace(Mesh& m, int f);
Rgba sampleTexture(const ImageU8& t, const Vec2f& uv);
void bakeVertexColors(Mesh& m);     // Textur -> Eckpunktfarben, UV/Textur entfernen
bool dropInvalid(Mesh& m);          // NaN-Punkte, falsche Indizes und Dreiecke mit doppelten Ecken entfernen; true = geändert
void splitFans(Mesh& m, const std::vector<int>& adj);  // jeden Eckpunkt mit mehreren Fächern aufteilen
double meanEdgeLength(const Mesh& m);
/// Randschleifen aus einer Nachbarschaft (folgt dem Fächer, daher auch bei Fliegen-Punkten eindeutig).
std::vector<std::vector<int>> traceBoundary(const std::vector<Vec3i>& F, const std::vector<int>& adj);

/// Netz entlang s = 0 beschneiden (s >= 0 bleibt), siehe mesh_cut.cpp.
void clipField(Mesh& m, const std::vector<float>& s, std::vector<uint8_t>& on, const Vec3d* plane,
               const std::function<Vec3f(const Vec3f&)>& project);
/// Reine PoissonRecon-Lösung (poisson_mesh.cpp, eigenes Übersetzungsziel ohne Rückgriff auf den restlichen Kern).
/// depth: lokale Auflösungstiefe je Eckpunkt (hoch = dicht abgetastet).
void poissonSolve(const PointCloud& c, int depth, float pointWeight, int threads, Mesh& out, std::vector<float>& density);

}  // namespace scany::topo

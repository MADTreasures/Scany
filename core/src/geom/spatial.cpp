// Räumliche Suche: KD-Baum über Punkte (nanoflann) und BVH über Dreiecke.
#include <cmath>
#include <limits>
#include <nanoflann.hpp>
#include "geom/mesh_ops.h"
#include "geom/topology.h"

namespace scany {
using namespace topo;

// ---- Punkte ---------------------------------------------------------------------------------
struct PointIndex::Impl {
  std::vector<Vec3f> P;
  std::vector<int> id;  // nur belegt, wenn ungültige Punkte ausgelassen wurden
  size_t kdtree_get_point_count() const { return P.size(); }
  float kdtree_get_pt(size_t i, size_t d) const { return P[i][(int)d]; }
  template <class B> bool kdtree_get_bbox(B&) const { return false; }
  using Tree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, Impl>, Impl, 3, int>;
  std::unique_ptr<Tree> t;
  int real(int i) const { return id.empty() ? i : id[i]; }
};

PointIndex::PointIndex(const std::vector<Vec3f>& P) : d(new Impl) {
  bool all = true;
  for (auto& p : P) if (!finite(p)) { all = false; break; }
  if (all) d->P = P;
  else for (size_t i = 0; i < P.size(); i++) if (finite(P[i])) { d->P.push_back(P[i]); d->id.push_back((int)i); }
  if (d->P.empty()) return;
  unsigned threads = d->P.size() > 100000 ? (unsigned)threadCount() : 1;
  d->t.reset(new Impl::Tree(3, *d, nanoflann::KDTreeSingleIndexAdaptorParams(12, nanoflann::KDTreeSingleIndexAdaptorFlags::None, threads)));
}
PointIndex::~PointIndex() = default;

int PointIndex::nearest(const Vec3f& q, float* dist2) const {
  int i = -1;
  float d2 = std::numeric_limits<float>::max();
  if (d->t && finite(q)) {
    nanoflann::KNNResultSet<float, int> rs(1);
    rs.init(&i, &d2);
    d->t->findNeighbors(rs, q.data());
    if (rs.size() == 0) i = -1;
  }
  if (dist2) *dist2 = d2;
  return i < 0 ? -1 : d->real(i);
}

void PointIndex::knn(const Vec3f& q, int k, std::vector<int>& idx, std::vector<float>& d2) const {
  if (!d->t || k <= 0 || !finite(q)) { idx.clear(); d2.clear(); return; }
  k = std::min<int>(k, (int)d->P.size());
  idx.resize(k);
  d2.resize(k);
  nanoflann::KNNResultSet<float, int> rs(k);
  rs.init(idx.data(), d2.data());
  d->t->findNeighbors(rs, q.data());
  idx.resize(rs.size());
  d2.resize(rs.size());
  if (!d->id.empty()) for (int& i : idx) i = d->id[i];
}

namespace {
// eigene Ergebnismenge für nanoflann: nur Indizes, unsortiert
struct RadiusSet {
  using DistanceType = float;
  using IndexType = int;
  std::vector<int>& out;
  float r2;
  size_t size() const { return out.size(); }
  bool empty() const { return out.empty(); }
  bool full() const { return true; }
  bool addPoint(float dist, int i) { if (dist <= r2) out.push_back(i); return true; }
  float worstDist() const { return std::nextafter(r2, 1e30f); }
  void sort() {}
};
}  // namespace

void PointIndex::radius(const Vec3f& q, float r, std::vector<int>& idx) const {
  idx.clear();
  if (!d->t || !(r > 0) || !finite(q)) return;
  RadiusSet rs{idx, r * r};
  d->t->findNeighbors(rs, q.data());
  if (!d->id.empty()) for (int& i : idx) i = d->id[i];
}

// ---- Dreiecke -------------------------------------------------------------------------------
namespace {
constexpr int kLeaf = 4;
struct Box { float lo[3], hi[3]; };
inline float boxDist2(const Box& b, const Vec3f& q) {
  float s = 0;
  for (int i = 0; i < 3; i++) { float d = std::max(std::max(b.lo[i] - q[i], q[i] - b.hi[i]), 0.f); s += d * d; }
  return s;
}
// Ericson, Real-Time Collision Detection
Vec3f closestOnTriangle(const Vec3f& p, const Vec3f& a, const Vec3f& b, const Vec3f& c) {
  Vec3f ab = b - a, ac = c - a, ap = p - a;
  float d1 = ab.dot(ap), d2 = ac.dot(ap);
  if (d1 <= 0 && d2 <= 0) return a;
  Vec3f bp = p - b;
  float d3 = ab.dot(bp), d4 = ac.dot(bp);
  if (d3 >= 0 && d4 <= d3) return b;
  float vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / std::max(d1 - d3, 1e-30f));
  Vec3f cp = p - c;
  float d5 = ab.dot(cp), d6 = ac.dot(cp);
  if (d6 >= 0 && d5 <= d6) return c;
  float vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / std::max(d2 - d6, 1e-30f));
  float va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return b + (c - b) * ((d4 - d3) / std::max((d4 - d3) + (d5 - d6), 1e-30f));
  float den = va + vb + vc;
  if (!(den > 0)) return a;
  return a + ab * (vb / den) + ac * (vc / den);
}
}  // namespace

// Balancierter Baum in Halden-Nummerierung: Kinder von i sind 2i+1 und 2i+2, Bereiche ergeben sich aus der Teilung.
struct MeshIndex::Impl {
  const Mesh& m;
  std::vector<int> order;
  std::vector<Box> box;
  explicit Impl(const Mesh& mesh) : m(mesh) {}
  static size_t half(size_t n) { return (n / 2 + kLeaf - 1) / kLeaf * kLeaf; }

  void build() {
    size_t nF = m.F.size();
    order.clear();
    order.reserve(nF);
    int nV = (int)m.V.size();
    for (size_t f = 0; f < nF; f++) {
      auto& t = m.F[f];
      bool ok = true;
      for (int i = 0; i < 3; i++) ok = ok && t[i] >= 0 && t[i] < nV && finite(m.V[t[i]]);
      if (ok) order.push_back((int)f);
    }
    if (order.empty()) return;
    struct Task { size_t node, a, b; };
    std::vector<Task> lvl{{0, 0, order.size()}}, next;
    size_t depth = 0;
    for (size_t n = order.size(); n > (size_t)kLeaf; n = std::max(half(n), n - half(n))) depth++;
    box.resize(((size_t)2 << depth) - 1);
    std::vector<Vec3f> cen(nF);
    parallelFor(order.size(), 8192, [&](size_t i) {
      auto& t = m.F[order[i]];
      cen[order[i]] = m.V[t[0]] + m.V[t[1]] + m.V[t[2]];
    });
    // obere Ebenen: je Ebene parallel; danach vollständige Teilbäume parallel
    while (!lvl.empty() && lvl.size() < 64) {
      next.assign(lvl.size() * 2, {0, 0, 0});
      parallelFor(lvl.size(), 1, [&](size_t i) {
        Task t = lvl[i];
        if (t.b - t.a <= (size_t)kLeaf) { build(t.node, t.a, t.b, cen); return; }
        size_t mid = split(t.a, t.b, cen);
        next[2 * i] = {2 * t.node + 1, t.a, mid};
        next[2 * i + 1] = {2 * t.node + 2, mid, t.b};
      });
      next.erase(std::remove_if(next.begin(), next.end(), [](const Task& t) { return t.a == t.b; }), next.end());
      lvl.swap(next);
    }
    size_t top = std::numeric_limits<size_t>::max();
    for (auto& t : lvl) top = std::min(top, t.node);
    parallelFor(lvl.size(), 1, [&](size_t i) { build(lvl[i].node, lvl[i].a, lvl[i].b, cen); });
    refit(0, 0, order.size(), top);
  }
  size_t split(size_t a, size_t b, const std::vector<Vec3f>& cen) {
    BBox bb;
    for (size_t i = a; i < b; i++) bb.add(cen[order[i]]);
    int ax;
    bb.size().maxCoeff(&ax);
    size_t mid = a + half(b - a);
    std::nth_element(order.begin() + (ptrdiff_t)a, order.begin() + (ptrdiff_t)mid, order.begin() + (ptrdiff_t)b,
                     [&](int x, int y) { return cen[x][ax] < cen[y][ax]; });
    return mid;
  }
  void join(size_t n) {
    const Box &l = box[2 * n + 1], &r = box[2 * n + 2];
    for (int k = 0; k < 3; k++) { box[n].lo[k] = std::min(l.lo[k], r.lo[k]); box[n].hi[k] = std::max(l.hi[k], r.hi[k]); }
  }
  void build(size_t n, size_t a, size_t b, const std::vector<Vec3f>& cen) {
    if (b - a <= (size_t)kLeaf) {
      BBox bb;
      for (size_t i = a; i < b; i++) for (int k = 0; k < 3; k++) bb.add(m.V[m.F[order[i]][k]]);
      for (int k = 0; k < 3; k++) { box[n].lo[k] = bb.lo[k]; box[n].hi[k] = bb.hi[k]; }
      return;
    }
    size_t mid = split(a, b, cen);
    build(2 * n + 1, a, mid, cen);
    build(2 * n + 2, mid, b, cen);
    join(n);
  }
  void refit(size_t n, size_t a, size_t b, size_t top) {
    if (n >= top || b - a <= (size_t)kLeaf) return;
    size_t mid = a + half(b - a);
    refit(2 * n + 1, a, mid, top);
    refit(2 * n + 2, mid, b, top);
    join(n);
  }
};

MeshIndex::MeshIndex(const Mesh& m) : d(new Impl(m)) { d->build(); }
MeshIndex::~MeshIndex() = default;

RayHit MeshIndex::raycast(const Vec3f& o, const Vec3f& dir, float tMax) const {
  RayHit hit;
  if (d->order.empty()) return hit;
  float best = tMax;
  Vec3f inv;
  for (int k = 0; k < 3; k++) inv[k] = std::fabs(dir[k]) > 1e-20f ? 1 / dir[k] : std::copysign(1e20f, dir[k]);
  auto enter = [&](const Box& b) {
    float t0 = 0, t1 = best;
    for (int k = 0; k < 3; k++) {
      float a = (b.lo[k] - o[k]) * inv[k], c = (b.hi[k] - o[k]) * inv[k];
      if (a > c) std::swap(a, c);
      t0 = std::max(t0, a);
      t1 = std::min(t1, c * 1.0000004f);
    }
    return t0 <= t1 ? t0 : 1e38f;
  };
  struct S { size_t n, a, b; float t; } st[64];
  int sp = 0;
  st[sp++] = {0, 0, d->order.size(), enter(d->box[0])};
  while (sp) {
    S s = st[--sp];
    if (s.t > best || s.t >= 1e38f) continue;
    if (s.b - s.a <= (size_t)kLeaf) {
      for (size_t i = s.a; i < s.b; i++) {
        int f = d->order[i];
        auto& t = d->m.F[f];
        const Vec3f &A = d->m.V[t[0]], &B = d->m.V[t[1]], &C = d->m.V[t[2]];
        Vec3f e1 = B - A, e2 = C - A, p = dir.cross(e2);
        float det = e1.dot(p);
        if (det == 0) continue;
        float id = 1 / det;
        Vec3f q = o - A;
        float u = q.dot(p) * id;
        if (!(u >= -1e-6f && u <= 1 + 1e-6f)) continue;
        Vec3f r = q.cross(e1);
        float v = dir.dot(r) * id;
        if (!(v >= -1e-6f && u + v <= 1 + 1e-6f)) continue;
        float tt = e2.dot(r) * id;
        if (tt >= 0 && tt < best) { best = tt; hit.face = f; hit.t = tt; hit.bary = Vec3f(1 - u - v, u, v); }
      }
      continue;
    }
    size_t mid = s.a + Impl::half(s.b - s.a);
    float tl = enter(d->box[2 * s.n + 1]), tr = enter(d->box[2 * s.n + 2]);
    S l{2 * s.n + 1, s.a, mid, tl}, r{2 * s.n + 2, mid, s.b, tr};
    if (tl < tr) std::swap(l, r);
    if (l.t < 1e38f) st[sp++] = l;  // der nähere Ast liegt oben
    if (r.t < 1e38f) st[sp++] = r;
  }
  if (hit.face >= 0) hit.p = o + dir * hit.t;
  return hit;
}

MeshIndex::Closest MeshIndex::closest(const Vec3f& q, float maxDist) const {
  Closest c;
  if (d->order.empty() || !finite(q)) return c;
  float best = maxDist < 1e18f ? maxDist * maxDist * 1.000001f : 1e36f;
  struct S { size_t n, a, b; float t; } st[64];
  int sp = 0;
  st[sp++] = {0, 0, d->order.size(), boxDist2(d->box[0], q)};
  while (sp) {
    S s = st[--sp];
    if (s.t > best) continue;
    if (s.b - s.a <= (size_t)kLeaf) {
      for (size_t i = s.a; i < s.b; i++) {
        auto& t = d->m.F[d->order[i]];
        Vec3f p = closestOnTriangle(q, d->m.V[t[0]], d->m.V[t[1]], d->m.V[t[2]]);
        float d2 = (p - q).squaredNorm();
        if (d2 < best || (c.face < 0 && d2 <= best)) { best = d2; c.face = d->order[i]; c.p = p; }
      }
      continue;
    }
    size_t mid = s.a + Impl::half(s.b - s.a);
    S l{2 * s.n + 1, s.a, mid, boxDist2(d->box[2 * s.n + 1], q)}, r{2 * s.n + 2, mid, s.b, boxDist2(d->box[2 * s.n + 2], q)};
    if (l.t < r.t) std::swap(l, r);
    if (l.t <= best) st[sp++] = l;
    if (r.t <= best) st[sp++] = r;
  }
  if (c.face >= 0) c.dist = std::sqrt(best);
  return c;
}

// ---- Soll/Ist-Abweichung --------------------------------------------------------------------
std::vector<float> deviation(const Mesh& a, const Mesh& b, float maxDist, const Progress& p) {
  std::vector<float> r(a.V.size(), std::numeric_limits<float>::quiet_NaN());
  if (a.V.empty()) return r;
  if (b.empty()) throw Error("Das Vergleichsmodell enthält keine Flächen.");
  report(p, 0, "Abweichung wird berechnet");
  MeshIndex idx(b);
  auto adj = adjacency(b.F, b.V.size());
  // winkelgewichtete Pseudonormalen: Vorzeichen stimmt auch, wenn der nächste Punkt auf Kante oder Ecke liegt
  std::vector<Vec3f> vn(b.V.size(), Vec3f::Zero());
  for (size_t f = 0; f < b.F.size(); f++) {
    Vec3f n = faceNormal(b, (int)f);
    for (int i = 0; i < 3; i++) {
      Vec3f u = b.V[b.F[f][(i + 1) % 3]] - b.V[b.F[f][i]], w = b.V[b.F[f][(i + 2) % 3]] - b.V[b.F[f][i]];
      vn[b.F[f][i]] += n * std::atan2(u.cross(w).norm(), u.dot(w));
    }
  }
  float lim = maxDist > 0 ? maxDist : 1e30f;
  const size_t chunk = 200000;
  for (size_t s = 0; s < a.V.size(); s += chunk) {
    report(p, 0.1f + 0.9f * (float)s / a.V.size(), "Abweichung wird berechnet");
    parallelFor(std::min(chunk, a.V.size() - s), 256, [&](size_t k) {
      size_t i = s + k;
      auto c = idx.closest(a.V[i], lim);
      if (c.face < 0) return;
      auto& t = b.F[c.face];
      const Vec3f &A = b.V[t[0]], &B = b.V[t[1]], &C = b.V[t[2]];
      Vec3f n = (B - A).cross(C - A);
      float n2 = n.squaredNorm(), w[3] = {1, 0, 0};
      if (n2 > 0) {
        w[0] = (C - B).cross(c.p - B).dot(n) / n2;
        w[1] = (A - C).cross(c.p - C).dot(n) / n2;
        w[2] = 1 - w[0] - w[1];
      }
      const float e = 1e-4f;
      int zero = (w[0] < e) + (w[1] < e) + (w[2] < e);
      if (zero >= 2 || n2 == 0) n = vn[t[w[0] > w[1] ? (w[0] > w[2] ? 0 : 2) : (w[1] > w[2] ? 1 : 2)]];
      else if (zero == 1) {
        int o = w[0] < e ? 0 : w[1] < e ? 1 : 2, g = adj[3 * c.face + (o + 1) % 3];  // Kante gegenüber von Ecke o
        n = faceNormal(b, c.face) + (g >= 0 ? faceNormal(b, g / 3) : Vec3f(Vec3f::Zero()));
      }
      r[i] = (a.V[i] - c.p).dot(n) < 0 ? -c.dist : c.dist;
    });
  }
  report(p, 1, "Abweichung berechnet");
  return r;
}

}  // namespace scany

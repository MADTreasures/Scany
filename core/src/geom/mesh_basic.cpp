// Grundoperationen auf Dreiecksnetzen und gemeinsame Topologie-Helfer.
#include <cmath>
#include <cstring>
#include "geom/mesh_ops.h"
#include "geom/topology.h"

namespace scany {
namespace topo {

EdgeBuckets edgeBuckets(const std::vector<Vec3i>& F, size_t nV) {
  EdgeBuckets b;
  b.off.assign(nV + 1, 0);
  size_t nH = F.size() * 3;
  for (auto& f : F)
    for (int i = 0; i < 3; i++) b.off[std::min(f[i], f[(i + 1) % 3]) + 1]++;
  for (size_t v = 0; v < nV; v++) b.off[v + 1] += b.off[v];
  b.e.resize(nH);
  std::vector<uint32_t> pos(b.off.begin(), b.off.end() - 1);
  for (size_t f = 0; f < F.size(); f++)
    for (int i = 0; i < 3; i++) {
      int a = F[f][i], c = F[f][(i + 1) % 3];
      b.e[pos[std::min(a, c)]++] = {std::max(a, c), (int)(3 * f + i)};
    }
  parallelFor(nV, 4096, [&](size_t v) {
    auto s = b.e.begin() + b.off[v], t = b.e.begin() + b.off[v + 1];
    if (t - s > 1) std::sort(s, t, [](const EdgeBuckets::E& x, const EdgeBuckets::E& y) { return x.v != y.v ? x.v < y.v : x.h < y.h; });
  });
  return b;
}

std::vector<int> adjacency(const std::vector<Vec3i>& F, size_t nV, size_t* bad) {
  std::vector<int> adj(F.size() * 3, -1);
  auto b = edgeBuckets(F, nV);
  size_t nBad = 0;
  forEachEdge(b, [&](int, int, const EdgeBuckets::E* e, int n) {
    if (n == 1) return;
    if (n == 2 && from(F, e[0].h) != from(F, e[1].h)) {
      adj[e[0].h] = e[1].h;
      adj[e[1].h] = e[0].h;
      return;
    }
    nBad++;
    for (int i = 0; i < n; i++) adj[e[i].h] = -2;
  });
  if (bad) *bad = nBad;
  return adj;
}

Corners vertexCorners(const std::vector<Vec3i>& F, size_t nV) {
  Corners c;
  c.off.assign(nV + 1, 0);
  for (auto& f : F) for (int i = 0; i < 3; i++) c.off[f[i] + 1]++;
  for (size_t v = 0; v < nV; v++) c.off[v + 1] += c.off[v];
  c.c.resize(F.size() * 3);
  std::vector<uint32_t> pos(c.off.begin(), c.off.end() - 1);
  for (size_t f = 0; f < F.size(); f++) for (int i = 0; i < 3; i++) c.c[pos[F[f][i]]++] = (int)(3 * f + i);
  return c;
}

Neighbors vertexNeighbors(const std::vector<Vec3i>& F, size_t nV, bool alongBoundary) {
  Neighbors r;
  auto b = edgeBuckets(F, nV);
  r.boundary.assign(nV, 0);
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E*, int n) { if (n == 1) r.boundary[a] = r.boundary[c] = 1; });
  r.off.assign(nV + 1, 0);
  auto use = [&](int a, int n) { return !(alongBoundary && r.boundary[a] && n != 1); };
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E*, int n) {
    if (use(a, n)) r.off[a + 1]++;
    if (use(c, n)) r.off[c + 1]++;
  });
  for (size_t v = 0; v < nV; v++) r.off[v + 1] += r.off[v];
  r.v.resize(r.off[nV]);
  std::vector<uint32_t> pos(r.off.begin(), r.off.end() - 1);
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E*, int n) {
    if (use(a, n)) r.v[pos[a]++] = c;
    if (use(c, n)) r.v[pos[c]++] = a;
  });
  return r;
}

void flipFace(Mesh& m, int f) {
  std::swap(m.F[f][1], m.F[f][2]);
  if (m.UV.size() == m.F.size() * 3) std::swap(m.UV[3 * f + 1], m.UV[3 * f + 2]);
}

Rgba sampleTexture(const ImageU8& t, const Vec2f& uv) {
  if (t.empty() || !std::isfinite(uv.x()) || !std::isfinite(uv.y())) return {200, 200, 200, 255};
  // bilinear, Ursprung unten links
  float x = std::clamp(uv.x() * t.w - 0.5f, 0.f, (float)t.w - 1), y = std::clamp((1 - uv.y()) * t.h - 0.5f, 0.f, (float)t.h - 1);
  int x0 = (int)x, y0 = (int)y, x1 = std::min(x0 + 1, t.w - 1), y1 = std::min(y0 + 1, t.h - 1);
  float fx = x - x0, fy = y - y0;
  Rgba r{0, 0, 0, 255};
  for (int c = 0; c < 3; c++) {
    int k = t.ch >= 3 ? c : 0;
    float a = t.at(x0, y0, k) * (1 - fx) + t.at(x1, y0, k) * fx, b = t.at(x0, y1, k) * (1 - fx) + t.at(x1, y1, k) * fx;
    r[c] = (uint8_t)std::lround(a * (1 - fy) + b * fy);
  }
  return r;
}

void bakeVertexColors(Mesh& m) {
  if (m.UV.size() == m.F.size() * 3 && m.texture && !m.texture->empty()) {
    std::vector<std::array<uint32_t, 4>> s(m.V.size(), {0, 0, 0, 0});
    std::vector<Rgba> cc(m.UV.size());
    parallelFor(m.UV.size(), 4096, [&](size_t i) { cc[i] = sampleTexture(*m.texture, m.UV[i]); });
    for (size_t f = 0; f < m.F.size(); f++)
      for (int i = 0; i < 3; i++) {
        auto& a = s[m.F[f][i]];
        for (int c = 0; c < 3; c++) a[c] += cc[3 * f + i][c];
        a[3]++;
      }
    m.C.assign(m.V.size(), Rgba{200, 200, 200, 255});
    for (size_t v = 0; v < m.V.size(); v++)
      if (s[v][3]) for (int c = 0; c < 3; c++) m.C[v][c] = (uint8_t)((s[v][c] + s[v][3] / 2) / s[v][3]);
  }
  m.UV.clear();
  m.texture.reset();
}

double meanEdgeLength(const Mesh& m) {
  if (m.F.empty()) return 0;
  double s = 0;
  for (auto& f : m.F) for (int i = 0; i < 3; i++) s += (m.V[f[i]] - m.V[f[(i + 1) % 3]]).norm();
  return s / (3.0 * m.F.size());
}

bool dropInvalid(Mesh& m) {
  size_t nV = m.V.size();
  // Attribute mit falscher Länge sind unbrauchbar
  if (m.N.size() != nV) m.N.clear();
  if (m.C.size() != nV) m.C.clear();
  if (m.UV.size() != m.F.size() * 3) { m.UV.clear(); m.texture.reset(); }
  if (m.tag.size() != m.F.size()) m.tag.clear();
  std::vector<uint8_t> del(m.F.size(), 0);
  bool any = false;
  for (size_t f = 0; f < m.F.size(); f++) {
    auto& t = m.F[f];
    bool bad = false;
    for (int i = 0; i < 3; i++) bad |= t[i] < 0 || (size_t)t[i] >= nV;
    if (!bad) bad = t[0] == t[1] || t[1] == t[2] || t[0] == t[2] || !finite(m.V[t[0]]) || !finite(m.V[t[1]]) || !finite(m.V[t[2]]);
    if (bad) { del[f] = 1; t = Vec3i(0, 0, 0); any = true; }
  }
  if (any) removeFaces(m, del);
  return any;
}

std::vector<std::vector<int>> traceBoundary(const std::vector<Vec3i>& F, const std::vector<int>& adj) {
  std::vector<std::vector<int>> loops;
  std::vector<uint8_t> done(adj.size(), 0);
  for (size_t s = 0; s < adj.size(); s++) {
    if (adj[s] != -1 || done[s]) continue;
    std::vector<int> L;
    int h = (int)s;
    bool ok = true;
    while (!done[h]) {
      done[h] = 1;
      L.push_back(from(F, h));
      int k = nxt(h);
      size_t guard = 0;
      while (adj[k] >= 0 && guard++ < adj.size()) k = nxt(adj[k]);
      if (adj[k] != -1) { ok = false; break; }  // läuft in eine nicht-mannigfaltige Kante
      h = k;
    }
    if (ok && h == (int)s && L.size() >= 2) loops.push_back(std::move(L));
  }
  return loops;
}

}  // namespace topo

using namespace topo;

void computeNormals(Mesh& m) {
  m.N.assign(m.V.size(), Vec3f::Zero());
  std::vector<Vec3f> fn(m.F.size());
  parallelFor(m.F.size(), 8192, [&](size_t f) {
    auto& t = m.F[f];
    fn[f] = (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]);
  });
  for (size_t f = 0; f < m.F.size(); f++) for (int i = 0; i < 3; i++) m.N[m.F[f][i]] += fn[f];
  parallelFor(m.V.size(), 8192, [&](size_t v) {
    float l = m.N[v].norm();
    m.N[v] = l > 1e-30f && std::isfinite(l) ? Vec3f(m.N[v] / l) : Vec3f(0, 0, 1);
  });
}

Vec3f faceNormal(const Mesh& m, int f) {
  auto& t = m.F[f];
  Vec3f n = (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]);
  float l = n.norm();
  return l > 1e-30f ? Vec3f(n / l) : Vec3f(Vec3f::Zero());
}

double meshArea(const Mesh& m) {
  double s = 0;
  for (auto& t : m.F) s += (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]).cast<double>().norm();
  return s / 2;
}

double meshVolume(const Mesh& m) {
  if (m.empty()) return 0;
  Vec3d o = m.V[m.F[0][0]].cast<double>();  // Bezugspunkt nahe am Netz -> weniger Auslöschung
  double s = 0;
  for (auto& t : m.F) {
    Vec3d a = m.V[t[0]].cast<double>() - o, b = m.V[t[1]].cast<double>() - o, c = m.V[t[2]].cast<double>() - o;
    s += a.dot(b.cross(c));
  }
  return s / 6;
}

void compact(Mesh& m) {
  std::vector<int> map(m.V.size(), -1);
  for (auto& t : m.F) for (int i = 0; i < 3; i++) map[t[i]] = 0;
  int n = 0;
  bool hasN = m.N.size() == m.V.size(), hasC = m.C.size() == m.V.size();
  for (size_t v = 0; v < map.size(); v++)
    if (map[v] == 0) {
      m.V[n] = m.V[v];
      if (hasN) m.N[n] = m.N[v];
      if (hasC) m.C[n] = m.C[v];
      map[v] = n++;
    }
  if ((size_t)n == m.V.size()) return;
  m.V.resize(n);
  if (hasN) m.N.resize(n); else m.N.clear();
  if (hasC) m.C.resize(n); else m.C.clear();
  for (auto& t : m.F) for (int i = 0; i < 3; i++) t[i] = map[t[i]];
}

void removeFaces(Mesh& m, const std::vector<uint8_t>& del) {
  if (del.size() != m.F.size()) throw Error("Interner Fehler: Auswahl passt nicht zum Netz.");
  bool hasUV = m.UV.size() == m.F.size() * 3, hasT = m.tag.size() == m.F.size();
  size_t n = 0;
  for (size_t f = 0; f < m.F.size(); f++) {
    if (del[f]) continue;
    if (n != f) {
      m.F[n] = m.F[f];
      if (hasUV) for (int i = 0; i < 3; i++) m.UV[3 * n + i] = m.UV[3 * f + i];
      if (hasT) m.tag[n] = m.tag[f];
    }
    n++;
  }
  m.F.resize(n);
  if (hasUV) m.UV.resize(3 * n); else m.UV.clear();
  if (hasT) m.tag.resize(n); else m.tag.clear();
  compact(m);
}

void append(Mesh& a, const Mesh& bIn) {
  if (bIn.V.empty()) return;
  if (a.V.empty()) { a = bIn; return; }
  Mesh bCopy;
  const Mesh* b = &bIn;
  auto own = [&]() -> Mesh& { if (b != &bCopy) { bCopy = bIn; b = &bCopy; } return bCopy; };
  auto textured = [](const Mesh& m) { return !m.F.empty() && m.UV.size() == m.F.size() * 3 && m.texture && !m.texture->empty(); };
  bool ta = textured(a), tb = textured(*b);
  if (ta && tb && a.texture != b->texture) {
    // Texturen nebeneinander in ein gemeinsames Bild legen
    const ImageU8 &A = *a.texture, &B = *b->texture;
    int W = A.w + B.w, H = std::max(A.h, B.h);
    if (W <= 16384 && A.ch == 3 && B.ch == 3) {
      auto T = std::make_shared<ImageU8>(W, H, 3, (uint8_t)128);
      for (int y = 0; y < A.h; y++) std::copy(A.row(y), A.row(y) + A.w * 3, T->row(H - A.h + y));
      for (int y = 0; y < B.h; y++) std::copy(B.row(y), B.row(y) + B.w * 3, T->row(H - B.h + y) + A.w * 3);
      Mesh& c = own();
      Vec2f sa((float)A.w / W, (float)A.h / H), sb((float)B.w / W, (float)B.h / H);
      for (auto& u : a.UV) u = u.cwiseProduct(sa);
      for (auto& u : c.UV) u = u.cwiseProduct(sb) + Vec2f(sa.x(), 0);
      a.texture = c.texture = T;
    } else {
      bakeVertexColors(a);
      bakeVertexColors(own());
    }
  } else if (ta != tb) {
    if (ta) bakeVertexColors(a);
    else bakeVertexColors(own());
  } else if (!ta) {
    a.UV.clear();
    a.texture.reset();
  }
  bool cA = a.C.size() == a.V.size(), cB = b->C.size() == b->V.size();
  bool nA = a.N.size() == a.V.size(), nB = b->N.size() == b->V.size();
  if (cA || cB) {
    if (!cA) a.C.assign(a.V.size(), Rgba{200, 200, 200, 255});
    if (!cB) own().C.assign(b->V.size(), Rgba{200, 200, 200, 255});
  }
  if (nA || nB) {
    if (!nA) computeNormals(a);
    if (!nB) computeNormals(own());
  }
  bool gA = a.tag.size() == a.F.size() && !a.tag.empty(), gB = b->tag.size() == b->F.size() && !b->tag.empty();
  if (gA || gB) {
    if (!gA) a.tag.assign(a.F.size(), -1);
    if (gB) a.tag.insert(a.tag.end(), b->tag.begin(), b->tag.end());
    else a.tag.resize(a.F.size() + b->F.size(), -1);
  } else a.tag.clear();
  int o = (int)a.V.size();
  a.V.insert(a.V.end(), b->V.begin(), b->V.end());
  if (nA || nB) a.N.insert(a.N.end(), b->N.begin(), b->N.end()); else a.N.clear();
  if (cA || cB) a.C.insert(a.C.end(), b->C.begin(), b->C.end()); else a.C.clear();
  if (!a.UV.empty() || (a.F.empty() && !b->UV.empty())) {
    a.UV.insert(a.UV.end(), b->UV.begin(), b->UV.end());
    if (!a.texture) a.texture = b->texture;
  }
  a.F.reserve(a.F.size() + b->F.size());
  for (auto& t : b->F) a.F.push_back(t + Vec3i::Constant(o));
}

void transform(Mesh& m, const Eigen::Affine3f& T) {
  parallelFor(m.V.size(), 16384, [&](size_t i) { m.V[i] = T * m.V[i]; });
  Mat3f L = T.linear();
  float det = L.determinant();
  if (!m.N.empty()) {
    Mat3f K = std::fabs(det) > 1e-30f ? Mat3f(L.inverse().transpose()) : Mat3f(Mat3f::Identity());
    parallelFor(m.N.size(), 16384, [&](size_t i) { m.N[i] = (K * m.N[i]).normalized(); });
  }
  // Spiegelung: Umlaufsinn drehen, damit das Netz außen außen bleibt
  if (det < 0) for (size_t f = 0; f < m.F.size(); f++) flipFace(m, (int)f);
}

void transform(PointCloud& c, const Eigen::Affine3f& T) {
  parallelFor(c.P.size(), 16384, [&](size_t i) { c.P[i] = T * c.P[i]; });
  if (c.N.empty()) return;
  Mat3f L = T.linear();
  Mat3f K = std::fabs(L.determinant()) > 1e-30f ? Mat3f(L.inverse().transpose()) : Mat3f(Mat3f::Identity());
  parallelFor(c.N.size(), 16384, [&](size_t i) { c.N[i] = (K * c.N[i]).normalized(); });
}

std::vector<int> faceComponents(const Mesh& m, int* count) {
  UnionFind uf(m.V.size());
  for (auto& t : m.F) { uf.unite(t[0], t[1]); uf.unite(t[1], t[2]); }
  std::vector<int> id(m.V.size(), -1), r(m.F.size());
  int n = 0;
  for (size_t f = 0; f < m.F.size(); f++) {
    int k = uf.find(m.F[f][0]);
    if (id[k] < 0) id[k] = n++;
    r[f] = id[k];
  }
  if (count) *count = n;
  return r;
}

MeshStats meshStats(const Mesh& m) {
  MeshStats s;
  s.vertices = m.V.size();
  s.faces = m.F.size();
  s.box = bboxOf(m.V);
  if (m.empty()) return s;
  int n = 0;
  faceComponents(m, &n);
  s.components = (size_t)n;
  size_t bad = 0;
  auto adj = adjacency(m.F, m.V.size(), &bad);
  s.nonManifoldEdges = bad;
  for (int a : adj) s.boundaryEdges += a == -1;
  s.boundaryLoops = s.boundaryEdges ? traceBoundary(m.F, adj).size() : 0;
  s.closed = s.boundaryEdges == 0 && bad == 0;
  s.area = meshArea(m);
  s.volume = meshVolume(m);
  return s;
}

int removeSmallComponents(Mesh& m, float minFraction, bool keepLargestOnly) {
  if (m.empty()) return 0;
  int n = 0;
  auto id = faceComponents(m, &n);
  if (n <= 1) return 0;
  std::vector<size_t> cnt(n, 0);
  for (int i : id) cnt[i]++;
  int big = (int)(std::max_element(cnt.begin(), cnt.end()) - cnt.begin());
  std::vector<uint8_t> drop(n, 0), del(m.F.size());
  int removed = 0;
  for (int i = 0; i < n; i++)
    if (i != big && (keepLargestOnly || cnt[i] < (double)minFraction * cnt[big])) { drop[i] = 1; removed++; }
  if (!removed) return 0;
  for (size_t f = 0; f < del.size(); f++) del[f] = drop[id[f]];
  removeFaces(m, del);
  return removed;
}

int weldVertices(Mesh& m, float eps) {
  size_t n = m.V.size();
  if (!n) return 0;
  // Verkettete Streutabelle über Gitterzellen; Kollisionen sind harmlos, weil der Abstand geprüft wird
  size_t cap = 1024;
  while (cap < n * 2) cap *= 2;
  std::vector<int> head(cap, -1), next(n, -1), map(n);
  auto hash = [&](int64_t x, int64_t y, int64_t z) {
    uint64_t h = (uint64_t)x * 0x9E3779B97F4A7C15ull ^ (uint64_t)y * 0xC2B2AE3D27D4EB4Full ^ (uint64_t)z * 0x165667B19E3779F9ull;
    h ^= h >> 29; h *= 0xBF58476D1CE4E5B9ull; h ^= h >> 32;
    return (size_t)(h & (cap - 1));
  };
  int merged = 0;
  if (!(eps > 0)) {
    for (size_t i = 0; i < n; i++) {
      Vec3f p = m.V[i] + Vec3f::Zero();  // -0 -> +0
      int32_t b[3];
      for (int k = 0; k < 3; k++) { float q = p[k] == 0 ? 0.f : p[k]; std::memcpy(&b[k], &q, 4); }
      size_t h = hash(b[0], b[1], b[2]);
      int j = head[h];
      while (j >= 0 && !(m.V[j] == m.V[i])) j = next[j];
      if (j >= 0) { map[i] = j; merged++; }
      else { map[i] = (int)i; next[i] = head[h]; head[h] = (int)i; }
    }
  } else {
    float cell = 2 * eps, inv = 1 / cell, e2 = eps * eps;
    for (size_t i = 0; i < n; i++) {
      const Vec3f& p = m.V[i];
      map[i] = (int)i;
      if (!finite(p)) continue;
      int64_t c[3], o[3];
      for (int k = 0; k < 3; k++) {
        float g = p[k] * inv, fl = std::floor(g);
        c[k] = (int64_t)fl;
        o[k] = g - fl < 0.5f ? -1 : 1;  // nur die nähere Nachbarzelle kann Partner enthalten
      }
      int best = -1;
      float bd = e2;
      for (int q = 0; q < 8; q++)
        for (int j = head[hash(c[0] + (q & 1 ? o[0] : 0), c[1] + (q & 2 ? o[1] : 0), c[2] + (q & 4 ? o[2] : 0))]; j >= 0; j = next[j]) {
          float d = (m.V[j] - p).squaredNorm();
          if (d <= bd) { bd = d; best = j; }
        }
      if (best >= 0) { map[i] = best; merged++; continue; }
      size_t h = hash(c[0], c[1], c[2]);
      next[i] = head[h];
      head[h] = (int)i;
    }
  }
  if (!merged) return 0;
  std::vector<uint8_t> del(m.F.size(), 0);
  bool any = false, hadN = m.N.size() == n;
  for (size_t f = 0; f < m.F.size(); f++) {
    auto& t = m.F[f];
    for (int i = 0; i < 3; i++) t[i] = map[t[i]];
    if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2]) del[f] = 1, any = true;
  }
  if (any) removeFaces(m, del);
  else compact(m);
  if (hadN) computeNormals(m);
  return merged;
}

}  // namespace scany

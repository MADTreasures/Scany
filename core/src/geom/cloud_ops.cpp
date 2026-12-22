// Punktwolken: Ausreißer, Verdichten, Normalen, MLS-Glättung, Abtasten von Netzen.
#include <Eigen/Dense>
#include <cmath>
#include "geom/mesh_ops.h"
#include "geom/topology.h"

namespace scany {
using namespace topo;
namespace {

void keepPoints(PointCloud& c, const std::vector<uint8_t>& keep) {
  size_t n = c.P.size(), k = 0;
  bool N = c.N.size() == n, C = c.C.size() == n, W = c.conf.size() == n;
  for (size_t i = 0; i < n; i++) {
    if (!keep[i]) continue;
    c.P[k] = c.P[i];
    if (N) c.N[k] = c.N[i];
    if (C) c.C[k] = c.C[i];
    if (W) c.conf[k] = c.conf[i];
    k++;
  }
  c.P.resize(k);
  c.N.resize(N ? k : 0);
  c.C.resize(C ? k : 0);
  c.conf.resize(W ? k : 0);
}

struct Rng {  // splitmix64, reproduzierbar je Startwert
  uint64_t s;
  uint64_t next() { uint64_t z = (s += 0x9E3779B97F4A7C15ull); z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull; z = (z ^ (z >> 27)) * 0x94D049BB133111EBull; return z ^ (z >> 31); }
  double uni() { return (double)(next() >> 11) * 0x1.0p-53; }
};

}  // namespace

int removeOutliers(PointCloud& c, int k, float stdMul, const Progress& p) {
  size_t n = c.P.size();
  std::vector<uint8_t> keep(n, 1);
  for (size_t i = 0; i < n; i++) keep[i] = finite(c.P[i]);
  report(p, 0, "Ausreißer werden gesucht");
  if (n > (size_t)k + 1 && k > 0) {
    PointIndex idx(c.P);
    std::vector<float> d(n, 0);
    const size_t chunk = 200000;
    for (size_t s = 0; s < n; s += chunk) {
      report(p, 0.1f + 0.85f * s / n, "Ausreißer werden gesucht");
      parallelRange(std::min(chunk, n - s), 512, [&](size_t a, size_t b) {
        std::vector<int> id;
        std::vector<float> d2;
        for (size_t i = s + a; i < s + b; i++) {
          if (!keep[i]) continue;
          idx.knn(c.P[i], k + 1, id, d2);  // enthält den Punkt selbst
          float t = 0;
          for (float x : d2) t += std::sqrt(x);
          d[i] = d2.size() > 1 ? t / (d2.size() - 1) : 0;
        }
      });
    }
    double m = 0, v = 0;
    size_t cnt = 0;
    for (size_t i = 0; i < n; i++) if (keep[i]) { m += d[i]; cnt++; }
    m /= std::max<size_t>(cnt, 1);
    for (size_t i = 0; i < n; i++) if (keep[i]) v += (d[i] - m) * (d[i] - m);
    double lim = m + stdMul * std::sqrt(v / std::max<size_t>(cnt, 1));
    for (size_t i = 0; i < n; i++) if (d[i] > lim) keep[i] = 0;
  }
  keepPoints(c, keep);
  report(p, 1, "Ausreißer entfernt");
  return (int)(n - c.P.size());
}

int removeIsolatedClusters(PointCloud& c, float linkDist, float minFraction) {
  size_t n = c.P.size();
  if (n < 2 || !(linkDist > 0)) return 0;
  // Zellen mit Kantenlänge linkDist/√3: Punkte derselben Zelle sind sicher verbunden
  float inv = std::sqrt(3.f) / linkDist;
  Vec3f lo = Vec3f::Constant(1e30f);
  for (auto& q : c.P) if (finite(q)) lo = lo.cwiseMin(q);
  struct K { uint64_t key; int i; };
  std::vector<K> ks(n);
  auto pack = [](uint64_t x, uint64_t y, uint64_t z) { return x << 42 | y << 21 | z; };
  const uint64_t none = ~0ull;
  parallelFor(n, 8192, [&](size_t i) {
    Vec3f g = (c.P[i] - lo) * inv;
    ks[i] = {finite(c.P[i]) ? pack((uint64_t)std::min(g.x() + 2, 2.09e6f), (uint64_t)std::min(g.y() + 2, 2.09e6f), (uint64_t)std::min(g.z() + 2, 2.09e6f)) : none, (int)i};
  });
  parallelSort(ks, [](const K& a, const K& b) { return a.key != b.key ? a.key < b.key : a.i < b.i; });
  std::vector<uint32_t> cs;
  for (size_t i = 0; i < n; i++) if (ks[i].key != none && (!i || ks[i].key != ks[i - 1].key)) cs.push_back((uint32_t)i);
  size_t nc = cs.size(), valid = n;
  while (valid && ks[valid - 1].key == none) valid--;
  cs.push_back((uint32_t)valid);
  size_t cap = 16;
  while (cap < nc * 2) cap *= 2;
  std::vector<int> table(cap, -1);
  auto slot = [&](uint64_t k) { k *= 0x9E3779B97F4A7C15ull; return (size_t)((k ^ (k >> 32)) & (cap - 1)); };
  for (size_t i = 0; i < nc; i++) { size_t s = slot(ks[cs[i]].key); while (table[s] >= 0) s = (s + 1) & (cap - 1); table[s] = (int)i; }
  auto find = [&](uint64_t key) { size_t s = slot(key); while (table[s] >= 0 && ks[cs[table[s]]].key != key) s = (s + 1) & (cap - 1); return table[s]; };
  std::vector<std::array<int, 3>> off;
  for (int x = -2; x <= 2; x++) for (int y = -2; y <= 2; y++) for (int z = -2; z <= 2; z++)
    if (x > 0 || (x == 0 && (y > 0 || (y == 0 && z > 0)))) off.push_back({x, y, z});
  std::sort(off.begin(), off.end(), [](auto& a, auto& b) { return a[0] * a[0] + a[1] * a[1] + a[2] * a[2] < b[0] * b[0] + b[1] * b[1] + b[2] * b[2]; });
  UnionFind uf(nc);
  float d2 = linkDist * linkDist;
  for (auto& o : off)
    for (size_t i = 0; i < nc; i++) {
      uint64_t k = ks[cs[i]].key;
      int64_t x = (int64_t)(k >> 42) + o[0], y = (int64_t)(k >> 21 & 0x1FFFFF) + o[1], z = (int64_t)(k & 0x1FFFFF) + o[2];
      if (x < 0 || y < 0 || z < 0) continue;
      int j = find(pack((uint64_t)x, (uint64_t)y, (uint64_t)z));
      if (j < 0 || uf.find((int)i) == uf.find(j)) continue;
      bool hit = false;
      for (uint32_t a = cs[i]; a < cs[i + 1] && !hit; a++)
        for (uint32_t b = cs[j]; b < cs[j + 1] && !hit; b++) hit = (c.P[ks[a].i] - c.P[ks[b].i]).squaredNorm() <= d2;
      if (hit) uf.unite((int)i, j);
    }
  std::vector<size_t> cnt(nc, 0);
  size_t big = 0;
  for (size_t i = 0; i < nc; i++) { auto& q = cnt[uf.find((int)i)]; q += cs[i + 1] - cs[i]; big = std::max(big, q); }
  std::vector<uint8_t> keep(n, 0);
  for (size_t i = 0; i < nc; i++)
    if (cnt[uf.find((int)i)] >= (double)minFraction * big) for (uint32_t a = cs[i]; a < cs[i + 1]; a++) keep[ks[a].i] = 1;
  keepPoints(c, keep);
  return (int)(n - c.P.size());
}

void voxelDownsample(PointCloud& c, float voxel) {
  size_t n = c.P.size();
  if (!n) return;
  if (!(voxel > 0)) throw Error("Die Voxelgröße muss größer als 0 sein.");
  Vec3f lo = Vec3f::Constant(1e30f);
  for (auto& q : c.P) if (finite(q)) lo = lo.cwiseMin(q);
  struct K { uint64_t key; int i; };
  std::vector<K> ks(n);
  double inv = 1.0 / voxel;
  parallelFor(n, 8192, [&](size_t i) {
    auto g = [&](int k) { return (uint64_t)std::min((c.P[i][k] - lo[k]) * inv, 2097151.0); };
    ks[i] = {finite(c.P[i]) ? g(0) << 42 | g(1) << 21 | g(2) : ~0ull, (int)i};
  });
  parallelSort(ks, [](const K& a, const K& b) { return a.key != b.key ? a.key < b.key : a.i < b.i; });
  bool N = c.N.size() == n, C = c.C.size() == n, W = c.conf.size() == n;
  PointCloud r;
  for (size_t i = 0; i < n && ks[i].key != ~0ull;) {
    size_t j = i;
    Vec3d s = Vec3d::Zero(), nn = s;
    double col[4] = {0, 0, 0, 0}, w = 0, cf = 0;
    for (; j < n && ks[j].key == ks[i].key; j++) {
      int q = ks[j].i;
      double k = W ? std::max(c.conf[q], 1e-6f) : 1.0;
      s += k * c.P[q].cast<double>();
      if (N) nn += k * c.N[q].cast<double>();
      if (C) for (int t = 0; t < 4; t++) col[t] += k * c.C[q][t];
      if (W) cf += c.conf[q];
      w += k;
    }
    r.P.push_back((s / w).cast<float>());
    if (N) r.N.push_back(nn.norm() > 1e-9 ? Vec3f(nn.normalized().cast<float>()) : c.N[ks[i].i]);
    if (C) { Rgba q; for (int t = 0; t < 4; t++) q[t] = (uint8_t)std::lround(col[t] / w); r.C.push_back(q); }
    if (W) r.conf.push_back((float)(cf / (j - i)));
    i = j;
  }
  c = std::move(r);
}

void estimateNormals(PointCloud& c, int k, const Vec3f* viewpoint, const Progress& p) {
  size_t n = c.P.size();
  c.N.assign(n, Vec3f(0, 0, 1));
  if (n < 3) return;
  k = std::clamp(k, 5, 64);
  int kg = std::min(k, 10);  // Nachbarn für den Orientierungsgraphen
  report(p, 0, "Normalen werden berechnet");
  PointIndex idx(c.P);
  std::vector<int> graph(viewpoint ? 0 : n * kg, -1);
  const size_t chunk = 200000;
  for (size_t s = 0; s < n; s += chunk) {
    report(p, 0.1f + 0.6f * s / n, "Normalen werden berechnet");
    parallelRange(std::min(chunk, n - s), 256, [&](size_t a, size_t b) {
      std::vector<int> id;
      std::vector<float> d2;
      for (size_t i = s + a; i < s + b; i++) {
        idx.knn(c.P[i], k + 1, id, d2);
        if (id.size() < 3) continue;
        Vec3f o = c.P[i];
        Vec3d m = Vec3d::Zero();
        Mat3d M = Mat3d::Zero();
        for (int j : id) { Vec3d q = (c.P[j] - o).cast<double>(); m += q; M += q * q.transpose(); }
        double w = 1.0 / id.size();
        m *= w;
        M = M * w - m * m.transpose();
        double tr = M.trace();
        if (tr > 0) {
          Eigen::SelfAdjointEigenSolver<Mat3d> es;
          es.computeDirect(M / tr);
          Vec3f q = es.eigenvectors().col(0).cast<float>();
          if (finite(q) && q.norm() > 0.5f) c.N[i] = q.normalized();
        }
        if (viewpoint) { if (c.N[i].dot(*viewpoint - o) < 0) c.N[i] = -c.N[i]; }
        else for (int t = 0, g = 0; t < (int)id.size() && g < kg; t++) if (id[t] != (int)i) graph[i * kg + g++] = id[t];
      }
    });
  }
  if (viewpoint) { report(p, 1, "Normalen berechnet"); return; }
  // Konsistente Orientierung: minimaler Spannbaum über 1-|n_i·n_j| (Kruskal mit Klassen statt Sortieren)
  report(p, 0.75f, "Normalen werden ausgerichtet");
  constexpr int B = 1024;
  std::vector<uint16_t> cls(graph.size(), B);
  std::vector<size_t> off(B + 2, 0);
  parallelFor(n, 4096, [&](size_t i) {
    for (int g = 0; g < kg; g++) {
      int j = graph[i * kg + g];
      if (j < 0) continue;
      float w = 1 - std::fabs(c.N[i].dot(c.N[j]));
      cls[i * kg + g] = (uint16_t)std::clamp((int)(w * B), 0, B - 1);
    }
  });
  for (uint16_t x : cls) off[x + 1]++;
  for (int i = 0; i <= B; i++) off[i + 1] += off[i];
  size_t used = off[B];
  std::vector<uint32_t> ord(used);
  {
    std::vector<size_t> pos(off.begin(), off.end());
    for (size_t e = 0; e < cls.size(); e++) if (cls[e] < B) ord[pos[cls[e]]++] = (uint32_t)e;
  }
  UnionFind uf(n);
  std::vector<std::array<int, 2>> tree;
  tree.reserve(n);
  for (uint32_t e : ord) { int i = (int)(e / kg), j = graph[e]; if (uf.unite(i, j)) tree.push_back({i, j}); }
  std::vector<uint32_t> to(n + 1, 0);
  for (auto& e : tree) { to[e[0] + 1]++; to[e[1] + 1]++; }
  for (size_t i = 0; i < n; i++) to[i + 1] += to[i];
  std::vector<int> nb(to[n]);
  {
    std::vector<uint32_t> pos(to.begin(), to.end() - 1);
    for (auto& e : tree) { nb[pos[e[0]]++] = e[1]; nb[pos[e[1]]++] = e[0]; }
  }
  // Startpunkt je Teil: am weitesten vom Schwerpunkt entfernt -> Normale zeigt dort nach außen
  std::vector<Vec3d> cen(n, Vec3d::Zero());
  std::vector<uint32_t> cnt(n, 0);
  std::vector<int> seed(n, -1);
  std::vector<double> far(n, -1);
  for (size_t i = 0; i < n; i++) if (finite(c.P[i])) { int r = uf.find((int)i); cen[r] += c.P[i].cast<double>(); cnt[r]++; }
  for (size_t i = 0; i < n; i++) {
    int r = uf.find((int)i);
    if (!cnt[r]) continue;
    double d = (c.P[i].cast<double>() - cen[r] / cnt[r]).squaredNorm();
    if (d > far[r]) { far[r] = d; seed[r] = (int)i; }
  }
  std::vector<uint8_t> done(n, 0);
  std::vector<int> q;
  for (size_t r = 0; r < n; r++) {
    if (seed[r] < 0) continue;
    int s = seed[r];
    if (c.N[s].cast<double>().dot(c.P[s].cast<double>() - cen[r] / cnt[r]) < 0) c.N[s] = -c.N[s];
    q.assign(1, s);
    done[s] = 1;
    for (size_t h = 0; h < q.size(); h++) {
      int i = q[h];
      for (uint32_t e = to[i]; e < to[i + 1]; e++) {
        int j = nb[e];
        if (done[j]) continue;
        done[j] = 1;
        if (c.N[i].dot(c.N[j]) < 0) c.N[j] = -c.N[j];
        q.push_back(j);
      }
    }
  }
  report(p, 1, "Normalen berechnet");
}

// Moving Least Squares: lokale Ebene, darüber quadratisches Höhenfeld; Punkt wird darauf projiziert.
void smoothMls(PointCloud& c, float radius, const Progress& p) {
  size_t n = c.P.size();
  if (!n) return;
  if (!(radius > 0)) throw Error("Der Glättungsradius muss größer als 0 sein.");
  report(p, 0, "Punktwolke wird geglättet");
  PointIndex idx(c.P);
  bool hasN = c.N.size() == n;
  std::vector<Vec3f> P(c.P), N(c.N);
  float is = 1 / (0.35f * radius * 0.35f * radius);
  const size_t chunk = 100000;
  for (size_t s = 0; s < n; s += chunk) {
    report(p, 0.05f + 0.95f * s / n, "Punktwolke wird geglättet");
    parallelRange(std::min(chunk, n - s), 128, [&](size_t a, size_t b) {
      std::vector<int> id;
      for (size_t i = s + a; i < s + b; i++) {
        if (!finite(c.P[i])) continue;
        idx.radius(c.P[i], radius, id);
        if (id.size() < 5) continue;
        size_t st = std::max<size_t>(1, id.size() / 96);  // sehr dichte Umgebungen ausdünnen
        const Vec3f o = c.P[i];
        Vec3d m = Vec3d::Zero();
        Mat3d M = Mat3d::Zero();
        double W = 0;
        for (size_t j = 0; j < id.size(); j += st) {
          Vec3d q = (c.P[id[j]] - o).cast<double>();
          double w = std::exp(-0.5 * q.squaredNorm() * is);
          m += w * q; M += w * q * q.transpose(); W += w;
        }
        m /= W;
        M = M / W - m * m.transpose();
        double tr = M.trace();
        if (!(tr > 0)) continue;
        Eigen::SelfAdjointEigenSolver<Mat3d> es;
        es.computeDirect(M / tr);
        Vec3d z = es.eigenvectors().col(0), x = es.eigenvectors().col(2), y = z.cross(x);
        if (!z.allFinite()) continue;
        Vec3d res = z * z.dot(m), nn = z;  // Projektion des Punkts (Ursprung) auf die Ebene durch m
        if (id.size() / st >= 10) {
          Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
          Eigen::Matrix<double, 6, 1> r = Eigen::Matrix<double, 6, 1>::Zero(), f;
          double h = 1.0 / radius;
          for (size_t j = 0; j < id.size(); j += st) {
            Vec3d d = (c.P[id[j]] - o).cast<double>();
            double w = std::exp(-0.5 * d.squaredNorm() * is), u = d.dot(x) * h, v = d.dot(y) * h, t = (d - m).dot(z);
            f << 1, u, v, u * u, u * v, v * v;
            A += w * f * f.transpose();
            r += w * t * f;
          }
          A.diagonal().array() += 1e-6 * A(0, 0);
          Eigen::Matrix<double, 6, 1> k = A.ldlt().solve(r);
          if (k.allFinite() && std::fabs(k[0]) < radius) {
            res = z * (z.dot(m) + k[0]);            // Höhe bei u=v=0, also direkt über dem Punkt
            nn = (z - (k[1] * h) * x - (k[2] * h) * y).normalized();
          }
        }
        P[i] = o + res.cast<float>();
        if (hasN) { Vec3f t = nn.cast<float>(); N[i] = t.dot(c.N[i]) < 0 ? Vec3f(-t) : t; }
      }
    });
  }
  c.P.swap(P);
  c.N.swap(N);
  report(p, 1, "Punktwolke geglättet");
}

PointCloud samplePoints(const Mesh& m, size_t n) {
  PointCloud c;
  if (m.empty() || !n) return c;
  std::vector<double> cum(m.F.size() + 1, 0);
  for (size_t f = 0; f < m.F.size(); f++) {
    auto& t = m.F[f];
    double a = (m.V[t[1]] - m.V[t[0]]).cross(m.V[t[2]] - m.V[t[0]]).cast<double>().norm();
    cum[f + 1] = cum[f] + (std::isfinite(a) ? a : 0);
  }
  double total = cum.back();
  if (!(total > 0)) return c;
  bool vN = m.N.size() == m.V.size(), tex = m.UV.size() == m.F.size() * 3 && m.texture && !m.texture->empty(), vC = m.C.size() == m.V.size();
  c.P.resize(n);
  c.N.resize(n);
  if (tex || vC) c.C.resize(n);
  parallelRange(n, 4096, [&](size_t a, size_t b) {
    Rng rng{a * 7919 + 12345};
    size_t f = 0;
    for (size_t i = a; i < b; i++) {
      double r = (i + rng.uni()) / n * total;  // geschichtet: gleichmäßige Verteilung über die Fläche
      if (i == a) f = (size_t)(std::upper_bound(cum.begin(), cum.end(), r) - cum.begin()) - 1;
      while (f + 1 < m.F.size() && cum[f + 1] <= r) f++;
      f = std::min(f, m.F.size() - 1);
      auto& t = m.F[f];
      float u = (float)std::sqrt(rng.uni()), v = (float)rng.uni();
      float w0 = 1 - u, w1 = u * (1 - v), w2 = u * v;
      c.P[i] = w0 * m.V[t[0]] + w1 * m.V[t[1]] + w2 * m.V[t[2]];
      Vec3f nn = vN ? Vec3f(w0 * m.N[t[0]] + w1 * m.N[t[1]] + w2 * m.N[t[2]]) : faceNormal(m, (int)f);
      c.N[i] = nn.norm() > 1e-6f ? Vec3f(nn.normalized()) : faceNormal(m, (int)f);
      if (tex) c.C[i] = sampleTexture(*m.texture, w0 * m.UV[3 * f] + w1 * m.UV[3 * f + 1] + w2 * m.UV[3 * f + 2]);
      else if (vC) for (int k = 0; k < 4; k++) c.C[i][k] = (uint8_t)std::lround(w0 * m.C[t[0]][k] + w1 * m.C[t[1]][k] + w2 * m.C[t[2]][k]);
    }
  });
  return c;
}

}  // namespace scany

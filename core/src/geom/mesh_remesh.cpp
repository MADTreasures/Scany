// Isotrope Neuvernetzung (teilen, zusammenziehen, kippen, entspannen, projizieren) und Loop-Unterteilung.
#include <cmath>
#include "geom/tri_topo.h"

namespace scany {
namespace topo {
namespace {

struct Remesher {
  TriTopo& t;
  Mesh& m;
  RemeshParams& rp;
  std::vector<uint8_t> cls;  // 0 glatt, 1 auf einer Kante/am Rand, 2 Ecke/fest
  float cosFeature = std::cos(40.f * (float)M_PI / 180);

  Vec3f normal(int f) const {
    auto& a = m.F[f];
    return (m.V[a[1]] - m.V[a[0]]).cross(m.V[a[2]] - m.V[a[0]]);
  }
  float size(int a, int b) const { return rp.size.empty() ? rp.L : 0.5f * (rp.size[a] + rp.size[b]); }
  bool feature(int h) const {
    int g = t.O[h];
    if (g < 0) return true;
    if (!m.tag.empty() && m.tag[h / 3] != m.tag[g / 3]) return true;
    if (!rp.features) return false;
    Vec3f a = normal(h / 3), b = normal(g / 3);
    return a.dot(b) < cosFeature * a.norm() * b.norm();
  }
  void classify() {
    cls.assign(m.V.size(), 0);
    parallelFor(m.V.size(), 2048, [&](size_t v) {
      if (t.VH[v] < 0) return;
      if (rp.lockBoundary) { cls[v] = t.boundary((int)v) ? 2 : 0; if (!rp.features || cls[v]) return; }
      int n = 0;
      Vec3f d[2];
      auto add = [&](int w) { if (n < 2) d[n] = (m.V[w] - m.V[v]).normalized(); n++; };
      int last = -1;
      t.faces((int)v, [&](int h) { if (feature(h)) add(t.to(h)); last = h; });
      if (t.O[prv(last)] < 0) add(t.apex(last));
      cls[v] = n == 0 ? 0 : n == 2 && d[0].dot(d[1]) < -0.6f ? 1 : 2;
    });
  }

  size_t splitLong() {
    size_t total = 0;
    for (int pass = 0; pass < 12; pass++) {
      struct L { float r; int h; };
      std::vector<L> e;
      for (size_t h = 0; h < t.O.size(); h++) {
        if (t.dead[h / 3] || t.O[h] > (int)h || (rp.lockBoundary && t.O[h] < 0)) continue;
        int a = t.from((int)h), b = t.to((int)h);
        float r = (m.V[a] - m.V[b]).norm() / size(a, b);
        if (r > 4.f / 3) e.push_back({r, (int)h});
      }
      if (e.empty()) break;
      parallelSort(e, [](const L& x, const L& y) { return x.r != y.r ? x.r > y.r : x.h < y.h; });
      for (auto& x : e) {
        if (t.live >= rp.maxFaces) return total;
        int a = t.from(x.h), b = t.to(x.h);
        float r = (m.V[a] - m.V[b]).norm() / size(a, b);
        if (std::fabs(r - x.r) > 1e-4f * x.r) continue;  // Halbkante wurde inzwischen umgebaut
        uint8_t c = feature(x.h) ? 1 : 0;
        t.split(x.h, 0.5f * (m.V[a] + m.V[b]));
        if (!rp.size.empty()) rp.size.push_back(0.5f * (rp.size[a] + rp.size[b]));
        cls.push_back(c);
        total++;
      }
    }
    return total;
  }

  bool ringOk(int v, int other, const Vec3f& p) const {
    bool ok = true;
    t.faces(v, [&](int h) {
      if (!ok) return;
      int b = t.to(h), c = t.apex(h);
      if (b == other || c == other) return;
      Vec3f n0 = (m.V[b] - m.V[v]).cross(m.V[c] - m.V[v]), n1 = (m.V[b] - p).cross(m.V[c] - p);
      float l0 = n0.norm(), l1 = n1.norm();
      if (n0.dot(n1) < 0.5f * l0 * l1 || (l1 <= 1e-12f && l0 > 0)) ok = false;
      if ((m.V[b] - p).norm() > 4.f / 3 * size(v, b)) ok = false;
    });
    return ok;
  }

  void collapseShort() {
    struct L { float r; int h; };
    std::vector<L> e;
    for (size_t h = 0; h < t.O.size(); h++) {
      if (t.dead[h / 3] || t.O[h] > (int)h) continue;
      int a = t.from((int)h), b = t.to((int)h);
      float r = (m.V[a] - m.V[b]).norm() / size(a, b);
      if (r < 0.8f) e.push_back({r, (int)h});
    }
    parallelSort(e, [](const L& x, const L& y) { return x.r != y.r ? x.r < y.r : x.h < y.h; });
    for (auto& x : e) {
      int h = x.h;
      if (t.dead[h / 3]) continue;
      int a = t.from(h), b = t.to(h);
      if ((m.V[a] - m.V[b]).norm() >= 0.8f * size(a, b)) continue;
      if (cls[a] > cls[b]) { if (t.O[h] < 0) { if (cls[a] == 2) continue; } else { h = t.O[h]; std::swap(a, b); } }
      if (cls[a] == 2) continue;
      if (cls[a] == 1 && !feature(h)) continue;
      if (rp.lockBoundary && t.O[h] < 0) continue;
      if (!t.linkOk(h)) continue;
      if (rp.lockBoundary && t.boundary(b)) {
        // keine neue Verbindung zwischen zwei Randpunkten erzeugen
        bool bad = false;
        t.neighbors(a, [&](int v) { bad |= v != b && t.boundary(v) && !t.connected(v, b); });
        if (bad) continue;
      }
      Vec3f p = cls[b] == 0 ? Vec3f(0.5f * (m.V[a] + m.V[b])) : m.V[b];
      if (!ringOk(a, b, p) || !ringOk(b, a, p)) continue;
      if (!m.C.empty() && cls[b] == 0) for (int i = 0; i < 4; i++) m.C[b][i] = (uint8_t)((m.C[a][i] + m.C[b][i] + 1) / 2);
      t.collapse(h);
      m.V[b] = p;
    }
  }

  // Delaunay-Kriterium: Summe der gegenüberliegenden Winkel > 180°
  void flipEdges() {
    for (int pass = 0; pass < 3; pass++) {
      size_t n = 0;
      for (size_t hh = 0; hh < t.O.size(); hh++) {
        int h = (int)hh, g = t.O[h];
        if (t.dead[h / 3] || g < h) continue;
        int a = t.from(h), b = t.to(h), c = t.apex(h), d = t.apex(g);
        if (c == d) continue;
        const Vec3f &A = m.V[a], &B = m.V[b], &C = m.V[c], &D = m.V[d];
        Vec3f n0 = (B - A).cross(C - A), n1 = (A - B).cross(D - B);
        float s0 = n0.norm(), s1 = n1.norm();
        // cot(c) + cot(d) < 0 <=> Winkelsumme > 180°
        float c0 = (A - C).dot(B - C), c1 = (A - D).dot(B - D);
        if (c0 * s1 + c1 * s0 >= -1e-4f * (std::fabs(c0) * s1 + std::fabs(c1) * s0) && s0 > 0 && s1 > 0) continue;
        if (feature(h)) continue;
        if (rp.lockBoundary && t.boundary(c) && t.boundary(d)) continue;
        Vec3f m0 = (D - A).cross(C - A), m1 = (B - D).cross(C - D);
        float q0 = m0.norm(), q1 = m1.norm();
        Vec3f avg = n0 + n1;
        float la = avg.norm();
        if (!(q0 > 1e-12f) || !(q1 > 1e-12f) || m0.dot(avg) < 0.8f * q0 * la || m1.dot(avg) < 0.8f * q1 * la) continue;
        if (t.connected(c, d)) continue;
        t.flip(h);
        n++;
      }
      if (n * 200 < t.live) break;
    }
  }

  void relax() {
    std::vector<Vec3f> out(m.V);
    parallelFor(m.V.size(), 1024, [&](size_t vv) {
      int v = (int)vv;
      if (t.VH[v] < 0 || cls[v] == 2) return;
      const Vec3f P = m.V[v];
      if (cls[v] == 1) {
        Vec3f s = Vec3f::Zero(), d = s, w[2];
        int n = 0, last = -1;
        t.faces(v, [&](int h) { if (feature(h) && n < 2) w[n++] = m.V[t.to(h)]; last = h; });
        if (t.O[prv(last)] < 0 && n < 2) w[n++] = m.V[t.apex(last)];
        if (n != 2) return;
        s = 0.5f * (w[0] + w[1]);
        d = (w[1] - w[0]).normalized();
        out[v] = P + 0.5f * d * d.dot(s - P);
        return;
      }
      Vec3f c = Vec3f::Zero(), N = c;
      float W = 0;
      t.faces(v, [&](int h) {
        const Vec3f &B = m.V[t.to(h)], &C = m.V[t.apex(h)];
        Vec3f n = (B - P).cross(C - P);
        float s = size(v, v), w = n.norm() / (s * s);
        c += w * (P + B + C) / 3;
        W += w;
        N += n;
      });
      float l = N.norm();
      if (!(W > 0) || !(l > 0)) return;
      N /= l;
      Vec3f d = c / W - P;
      Vec3f q = P + 0.8f * (d - N * N.dot(d));
      // Umklappen verhindern
      bool ok = true;
      t.faces(v, [&](int h) {
        const Vec3f &B = m.V[t.to(h)], &C = m.V[t.apex(h)];
        if ((B - q).cross(C - q).dot(N) <= 0 && (B - P).cross(C - P).dot(N) > 0) ok = false;
      });
      if (ok) out[v] = q;
    });
    m.V.swap(out);
    if (rp.project)
      parallelFor(m.V.size(), 256, [&](size_t v) {
        if (t.VH[v] < 0 || cls[v] == 2) return;
        auto c = rp.project->closest(m.V[v]);
        if (c.face >= 0) m.V[v] = c.p;
      });
  }
};

}  // namespace

void remeshCore(Mesh& m, RemeshParams& rp, const Progress& p, float p0, float p1) {
  m.UV.clear();
  m.texture.reset();
  m.N.clear();
  size_t nv = m.V.size();
  TriTopo t(m);
  if (!rp.size.empty() && m.V.size() != nv) rp.size.clear();
  Remesher r{t, m, rp, {}};
  for (int it = 0; it < rp.iterations; it++) {
    report(p, p0 + (p1 - p0) * it / rp.iterations, "Netz wird neu aufgeteilt");
    r.classify();
    r.splitLong();
    r.collapseShort();
    r.flipEdges();
    r.classify();
    r.relax();
  }
  // Größenfeld wird nur intern gebraucht; Reihenfolge der Eckpunkte bleibt beim Verdichten erhalten
  rp.size.clear();
  t.finish();
}

}  // namespace topo
using namespace topo;

void remeshIsotropic(Mesh& m, float edgeLength, int iterations, const Progress& p) {
  if (m.empty()) return;
  if (!(edgeLength > 0)) throw Error("Die Kantenlänge muss größer als 0 sein.");
  // erwartete Dreieckszahl: Fläche / (√3/4 · L²)
  double expect = meshArea(m) / (0.433 * edgeLength * edgeLength);
  if (expect > 5e6) throw Error("Die gewählte Kantenlänge ist zu klein für dieses Modell (mehr als 5 Millionen Dreiecke).");
  if (!m.UV.empty()) bakeVertexColors(m);
  bool hadN = !m.N.empty();
  dropInvalid(m);
  Mesh ref;
  ref.V = m.V;
  ref.F = m.F;
  MeshIndex idx(ref);
  RemeshParams rp;
  rp.L = edgeLength;
  rp.iterations = std::max(1, iterations);
  rp.project = &idx;
  remeshCore(m, rp, p);
  if (hadN) computeNormals(m);
  report(p, 1, "Netz neu aufgeteilt");
}

void subdivide(Mesh& m) {
  if (m.empty()) return;
  if (m.F.size() > 1500000) throw Error("Das Netz ist zu groß zum Unterteilen.");
  dropInvalid(m);
  size_t nV = m.V.size(), nF = m.F.size();
  bool hasC = !m.C.empty(), hasUV = !m.UV.empty(), hasT = !m.tag.empty(), hadN = !m.N.empty();
  auto b = edgeBuckets(m.F, nV);
  std::vector<int> mid(nF * 3);
  std::vector<Vec3f> V(m.V), sum(nV, Vec3f::Zero()), bsum(nV, Vec3f::Zero());
  std::vector<Rgba> C(m.C);
  std::vector<int> cnt(nV, 0), bcnt(nV, 0);
  forEachEdge(b, [&](int a, int c, const EdgeBuckets::E* e, int n) {
    int id = (int)V.size();
    Vec3f p = 0.5f * (m.V[a] + m.V[c]);
    if (n == 2) {
      Vec3f o = m.V[m.F[e[0].h / 3][(e[0].h + 2) % 3]] + m.V[m.F[e[1].h / 3][(e[1].h + 2) % 3]];
      p = 0.375f * (m.V[a] + m.V[c]) + 0.125f * o;
    } else {
      bsum[a] += m.V[c]; bsum[c] += m.V[a]; bcnt[a]++; bcnt[c]++;
    }
    sum[a] += m.V[c]; sum[c] += m.V[a]; cnt[a]++; cnt[c]++;
    V.push_back(p);
    if (hasC) {
      Rgba r;
      for (int i = 0; i < 4; i++) r[i] = (uint8_t)((m.C[a][i] + m.C[c][i] + 1) / 2);
      C.push_back(r);
    }
    for (int i = 0; i < n; i++) mid[e[i].h] = id;
  });
  for (size_t v = 0; v < nV; v++) {
    if (bcnt[v] == 2) V[v] = 0.75f * m.V[v] + 0.125f * bsum[v];
    else if (bcnt[v] == 0 && cnt[v] >= 3) {
      float n = (float)cnt[v], k = 0.375f + 0.25f * std::cos(2 * (float)M_PI / n);
      float beta = (0.625f - k * k) / n;
      V[v] = (1 - n * beta) * m.V[v] + beta * sum[v];
    }
  }
  std::vector<Vec3i> F(nF * 4);
  std::vector<Vec2f> UV(hasUV ? nF * 12 : 0);
  std::vector<int> tag(hasT ? nF * 4 : 0);
  parallelFor(nF, 4096, [&](size_t f) {
    auto& t = m.F[f];
    int e0 = mid[3 * f], e1 = mid[3 * f + 1], e2 = mid[3 * f + 2];
    F[4 * f] = Vec3i(t[0], e0, e2);
    F[4 * f + 1] = Vec3i(e0, t[1], e1);
    F[4 * f + 2] = Vec3i(e2, e1, t[2]);
    F[4 * f + 3] = Vec3i(e0, e1, e2);
    if (hasUV) {
      Vec2f u0 = m.UV[3 * f], u1 = m.UV[3 * f + 1], u2 = m.UV[3 * f + 2];
      Vec2f a = 0.5f * (u0 + u1), c = 0.5f * (u1 + u2), d = 0.5f * (u2 + u0);
      Vec2f q[12] = {u0, a, d, a, u1, c, d, c, u2, a, c, d};
      std::copy(q, q + 12, &UV[12 * f]);
    }
    if (hasT) for (int i = 0; i < 4; i++) tag[4 * f + i] = m.tag[f];
  });
  m.V.swap(V); m.F.swap(F); m.C.swap(C); m.UV.swap(UV); m.tag.swap(tag);
  m.N.clear();
  if (hadN) computeNormals(m);
}

}  // namespace scany

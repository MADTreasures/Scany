// Vereinfachung mit Quadric Error Metrics. Statt einer globalen Halde: Runden mit paralleler Kostenberechnung,
// die günstigsten Kanten werden sortiert und seriell zusammengezogen (je Eckpunkt höchstens einmal pro Runde).
#include <Eigen/Dense>
#include <cmath>
#include "geom/tri_topo.h"

namespace scany {
using namespace topo;
namespace {

// Quadrik im lokalen System ihres Eckpunkts (float genügt so auch bei großen Koordinaten)
struct Quadric {
  float a[6] = {0, 0, 0, 0, 0, 0};  // xx xy xz yy yz zz
  float b[3] = {0, 0, 0};
  float c = 0, w = 0;
  void addPlane(const Vec3f& n, float d, float wt) {
    a[0] += wt * n.x() * n.x(); a[1] += wt * n.x() * n.y(); a[2] += wt * n.x() * n.z();
    a[3] += wt * n.y() * n.y(); a[4] += wt * n.y() * n.z(); a[5] += wt * n.z() * n.z();
    for (int i = 0; i < 3; i++) b[i] += wt * d * n[i];
    c += wt * d * d;
  }
  Vec3f mul(const Vec3f& x) const {
    return {a[0] * x[0] + a[1] * x[1] + a[2] * x[2], a[1] * x[0] + a[3] * x[1] + a[4] * x[2], a[2] * x[0] + a[4] * x[1] + a[5] * x[2]};
  }
  // Ursprung um s verschieben (neuer Ursprung = alter + s)
  Quadric shifted(const Vec3f& s) const {
    Quadric q = *this;
    Vec3f As = mul(s), bv(b[0], b[1], b[2]);
    for (int i = 0; i < 3; i++) q.b[i] += As[i];
    q.c = std::max(0.f, c + 2 * bv.dot(s) + s.dot(As));
    return q;
  }
  void add(const Quadric& q) {
    for (int i = 0; i < 6; i++) a[i] += q.a[i];
    for (int i = 0; i < 3; i++) b[i] += q.b[i];
    c += q.c;
    w += q.w;
  }
  float eval(const Vec3f& x) const { return std::max(0.f, x.dot(mul(x)) + 2 * (b[0] * x[0] + b[1] * x[1] + b[2] * x[2]) + c); }
};

struct Eval { float cost, err2; Vec3f x; };  // x relativ zu from(h)

struct Decimator {
  TriTopo& t;
  Mesh& m;
  std::vector<Quadric> Q;
  std::vector<uint8_t> bnd;

  explicit Decimator(TriTopo& topo) : t(topo), m(topo.m), Q(m.V.size()), bnd(m.V.size(), 0) {
    std::vector<Vec3f> fn(m.F.size());
    parallelFor(m.F.size(), 8192, [&](size_t f) {
      fn[f] = (m.V[m.F[f][1]] - m.V[m.F[f][0]]).cross(m.V[m.F[f][2]] - m.V[m.F[f][0]]);
    });
    parallelFor(m.V.size(), 4096, [&](size_t v) {
      if (t.VH[v] < 0) return;
      bnd[v] = t.boundary((int)v);
      Quadric& q = Q[v];
      auto edgePlane = [&](int h, float k) {  // Ebene durch die Kante, senkrecht zum Dreieck
        Vec3f e = m.V[t.to(h)] - m.V[t.from(h)], n = e.cross(fn[h / 3]);
        float l = n.norm();
        if (l > 1e-20f) q.addPlane(n / l, 0, k * e.squaredNorm());
      };
      t.faces((int)v, [&](int h) {
        const Vec3f& n = fn[h / 3];
        float l = n.norm();
        if (l > 1e-20f) q.addPlane(n / l, 0, l / 6);
        q.w += l / 6;
        int p = prv(h);
        auto crease = [&](int x) {
          int o = t.O[x];
          if (o < 0) edgePlane(x, 2.f);
          else if (!m.tag.empty() && m.tag[x / 3] != m.tag[o / 3]) edgePlane(x, 1.f);
        };
        crease(h);
        crease(p);
      });
    });
  }

  Eval eval(int h) const {
    int a = t.from(h), b = t.to(h);
    Vec3f e = m.V[b] - m.V[a];
    Quadric q = Q[b].shifted(-e);
    q.add(Q[a]);
    float len2 = e.squaredNorm();
    Vec3f x;
    if (bnd[a] != bnd[b]) x = bnd[a] ? Vec3f(Vec3f::Zero()) : e;  // Rand nicht verziehen
    else {
      Vec3f mid = 0.5f * e;
      double tr = q.a[0] + q.a[3] + q.a[5], r = 3e-5 * tr + 1e-30;
      Mat3d A;
      A << q.a[0] + r, q.a[1], q.a[2], q.a[1], q.a[3] + r, q.a[4], q.a[2], q.a[4], q.a[5] + r;
      Vec3d rhs(r * mid.x() - q.b[0], r * mid.y() - q.b[1], r * mid.z() - q.b[2]);
      Mat3d inv;
      bool ok = false;
      double det = 0;
      A.computeInverseAndDetWithCheck(inv, det, ok, 0.0);
      x = ok ? Vec3f((inv * rhs).cast<float>()) : mid;
      if (!finite(x) || (x - mid).squaredNorm() > 2.f * len2) {
        float c0 = q.eval(Vec3f::Zero()), c1 = q.eval(mid), c2 = q.eval(e);
        x = c1 <= c0 && c1 <= c2 ? mid : c0 <= c2 ? Vec3f(Vec3f::Zero()) : e;
      }
    }
    float E = q.eval(x), w = std::max(q.w, 1e-20f);
    float cost = E + 1e-4f * w * len2;  // auf ebenen Flächen kurze Kanten zuerst
    if (!m.C.empty()) {
      const Rgba &ca = m.C[a], &cb = m.C[b];
      float dc = 0;
      for (int i = 0; i < 3; i++) { float d = (ca[i] - cb[i]) / 255.f; dc += d * d; }
      cost += 1e-3f * w * len2 * dc;    // Farbkanten bevorzugt behalten
    }
    return {cost, E / w, x};
  }

  // Dreiecke um v (ohne die beiden an der Kante) dürfen nicht umklappen
  bool ringOk(int v, int other, const Vec3f& p) const {
    bool ok = true;
    t.faces(v, [&](int h) {
      if (!ok) return;
      int b = t.to(h), c = t.apex(h);
      if (b == other || c == other) return;
      Vec3f B = m.V[b], C = m.V[c], bc = C - B;
      Vec3f n0 = (B - m.V[v]).cross(C - m.V[v]), n1 = (B - p).cross(C - p);
      float l0 = n0.norm(), l1 = n1.norm();
      float s1 = bc.squaredNorm() + (B - p).squaredNorm() + (C - p).squaredNorm();
      if (l1 <= 1e-4f * s1) {  // Nadel: nur erlaubt, wenn sie vorher schon schlechter war
        float s0 = bc.squaredNorm() + (B - m.V[v]).squaredNorm() + (C - m.V[v]).squaredNorm();
        if (l1 * s0 <= l0 * s1) { ok = false; return; }
      }
      if (n0.dot(n1) < 0.2f * l0 * l1) ok = false;
    });
    return ok;
  }

  bool tryCollapse(int h) {
    int a = t.from(h), b = t.to(h);
    if (!t.linkOk(h)) return false;
    Eval ev = eval(h);
    Vec3f A = m.V[a], e = m.V[b] - A, p = A + ev.x;
    if (!ringOk(a, b, p) || !ringOk(b, a, p)) return false;
    Quadric q = Q[b].shifted(ev.x - e);
    q.add(Q[a].shifted(ev.x));
    if (!m.C.empty()) {
      float l2 = e.squaredNorm(), s = l2 > 0 ? std::clamp(ev.x.dot(e) / l2, 0.f, 1.f) : 0.5f;
      for (int i = 0; i < 4; i++) m.C[b][i] = (uint8_t)std::lround(m.C[a][i] * (1 - s) + m.C[b][i] * s);
    }
    bnd[b] |= bnd[a];
    t.collapse(h);
    m.V[b] = p;
    Q[b] = q;
    return true;
  }
};

}  // namespace

// Netze mit Textur: UV-Koordinaten lassen sich beim Zusammenziehen nicht erhalten -> Textur wird in Eckpunktfarben übertragen.
void decimate(Mesh& m, size_t targetFaces, float maxError, const Progress& p) {
  report(p, 0, "Netz wird vereinfacht");
  bool byError = maxError > 0;
  if (targetFaces < 4) { if (!byError && targetFaces == 0) return; targetFaces = 4; }
  if (m.empty() || m.F.size() <= targetFaces) return;
  if (!m.UV.empty()) bakeVertexColors(m);
  bool hadN = !m.N.empty();
  m.N.clear();
  TriTopo t(m);
  size_t start = t.live;
  {
    Decimator d(t);
    float err2 = byError ? maxError * maxError : 1e30f;
    std::vector<int> faces(m.F.size());
    for (size_t i = 0; i < faces.size(); i++) faces[i] = (int)i;
    struct Cand { float cost; int h; };
    std::vector<Cand> cand, all;
    std::vector<uint32_t> locked(m.V.size(), 0);
    float frac = 0.15f;
    for (uint32_t round = 1; t.live > targetFaces; round++) {
      report(p, start > targetFaces ? 0.05f + 0.9f * (float)(start - t.live) / (float)(start - targetFaces) : 0.9f, "Netz wird vereinfacht");
      size_t n = 0;
      for (int f : faces) if (!t.dead[f]) faces[n++] = f;
      faces.resize(n);
      all.resize(3 * n);
      parallelFor(n, 1024, [&](size_t i) {
        for (int k = 0; k < 3; k++) {
          int h = 3 * faces[i] + k;
          Cand& c = all[3 * i + k];
          c = {1e30f, h};
          if (t.O[h] > h) continue;  // jede Kante einmal
          Eval e = d.eval(h);
          if (e.err2 <= err2) c.cost = e.cost;
        }
      });
      cand.clear();
      for (auto& c : all) if (c.cost < 1e29f) cand.push_back(c);
      if (cand.empty()) break;
      size_t need = (t.live - targetFaces + 1) / 2;
      size_t k = std::min(cand.size(), std::max<size_t>((size_t)(cand.size() * frac), 16));
      k = std::min(k, std::max<size_t>(need * 2, 16));
      if (k < cand.size()) {
        std::nth_element(cand.begin(), cand.begin() + (ptrdiff_t)k, cand.end(), [](const Cand& x, const Cand& y) { return x.cost < y.cost; });
        cand.resize(k);
      }
      parallelSort(cand, [](const Cand& x, const Cand& y) { return x.cost != y.cost ? x.cost < y.cost : x.h < y.h; });
      size_t done = 0;
      for (auto& c : cand) {
        if (t.live <= targetFaces) break;
        if (t.dead[c.h / 3]) continue;
        int a = t.from(c.h), b = t.to(c.h);
        if (locked[a] == round || locked[b] == round) continue;
        if (!d.tryCollapse(c.h)) continue;
        locked[b] = round;
        done++;
      }
      if (done * 50 < std::min(k, need)) {  // kaum Fortschritt: mehr Kandidaten zulassen
        if (!done && k >= all.size() / 3) break;
        if (!done && frac >= 1) break;
        frac = std::min(1.f, frac * 2);
      }
    }
  }
  t.finish();
  if (hadN) computeNormals(m);
  report(p, 1, "Netz vereinfacht");
}

}  // namespace scany
